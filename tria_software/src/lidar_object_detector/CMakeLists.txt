cmake_minimum_required(VERSION 3.8)
project(lidar_object_detector)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# LiDAR Only Odometer
add_executable(dbscan_clustering_node src/dbscan_clustering_node.cpp)

target_include_directories(dbscan_clustering_node
  SYSTEM PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> 
)
ament_target_dependencies(dbscan_clustering_node
 rclcpp 
 sensor_msgs 
 vision_msgs 
 tf2_ros
)

install(TARGETS
  dbscan_clustering_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
