cmake_minimum_required(VERSION 3.8)
project(machine_controller)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action)
find_package(tria_msgs REQUIRED)
find_package(tria_auto_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

# CascadePositionController
add_executable(cascade_position_controller src/cascade_position_controller.cpp)
target_include_directories(cascade_position_controller
  SYSTEM PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> 
)
ament_target_dependencies(cascade_position_controller 
  rclcpp 
  rclcpp_action 
  tria_msgs 
  tria_auto_msgs 
  std_msgs
)

# MppiPositionController
add_executable(mppi_position_controller src/mppi_position_controller.cpp)
target_include_directories(mppi_position_controller
  SYSTEM PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> 
)
ament_target_dependencies(mppi_position_controller 
  rclcpp 
  rclcpp_action 
  tria_msgs 
  tria_auto_msgs 
  std_msgs
)

# TorqueController
add_executable(torque_controller src/torque_controller.cpp)
target_include_directories(torque_controller
  SYSTEM PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> 
)
ament_target_dependencies(torque_controller 
  rclcpp 
  rclcpp_action 
  tria_msgs 
  tria_auto_msgs 
  std_msgs
)


# LqrPositionController
add_executable(lqr_position_controller src/lqr_position_controller.cpp)
target_include_directories(lqr_position_controller
  SYSTEM PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(lqr_position_controller Eigen3::Eigen)
ament_target_dependencies(lqr_position_controller
  rclcpp
  rclcpp_action
  tria_msgs
  tria_auto_msgs
  std_msgs
)

# MachineMerger
add_executable(machine_merger src/machine_merger.cpp)
target_include_directories(machine_merger
  SYSTEM PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> 
)
ament_target_dependencies(machine_merger rclcpp tria_msgs std_msgs)

install(TARGETS
  cascade_position_controller
  mppi_position_controller
  torque_controller
  lqr_position_controller
  machine_merger
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_lqr_utils test/test_lqr_utils.cpp)
  target_include_directories(test_lqr_utils PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  target_link_libraries(test_lqr_utils Eigen3::Eigen)
endif()

ament_package()