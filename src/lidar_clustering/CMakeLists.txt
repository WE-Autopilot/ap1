cmake_minimum_required(VERSION 3.8)
project(ap1_lidar_clustering)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ap1_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters kdtree search segmentation)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)

# --- Clustering core: PCL only, no ROS, unit tested on its own ---
add_library(${PROJECT_NAME}_core SHARED
  src/euclidean_clusterer.cpp
)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
# SYSTEM keeps -Wpedantic quiet about PCL's own headers.
target_include_directories(${PROJECT_NAME}_core SYSTEM PUBLIC ${PCL_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME}_core PUBLIC ${PCL_LIBRARIES})

# --- ROS node (component + standalone executable) ---
add_library(${PROJECT_NAME}_node SHARED
  src/lidar_clustering_node.cpp
)
target_link_libraries(${PROJECT_NAME}_node ${PROJECT_NAME}_core)
ament_target_dependencies(${PROJECT_NAME}_node
  ap1_msgs
  geometry_msgs
  pcl_conversions
  rclcpp
  rclcpp_components
  sensor_msgs
  std_msgs
  tf2
  tf2_ros
  tf2_sensor_msgs
)
rclcpp_components_register_node(${PROJECT_NAME}_node
  PLUGIN "ap1::lidar_clustering::LidarClusteringNode"
  EXECUTABLE lidar_clustering_node
)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(
  TARGETS ${PROJECT_NAME}_core ${PROJECT_NAME}_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_euclidean_clusterer test/test_euclidean_clusterer.cpp)
  target_link_libraries(test_euclidean_clusterer ${PROJECT_NAME}_core)
endif()

ament_package()
