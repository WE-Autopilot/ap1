cmake_minimum_required(VERSION 3.8)
project(ap1_localization)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(PCL REQUIRED)
find_package(ap1_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(autoware_internal_debug_msgs REQUIRED)

add_executable(localization_node
  src/localization_node.cpp
  src/ndt_matcher.cpp
)

target_include_directories(localization_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
)

ament_target_dependencies(localization_node
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  pcl_conversions
  pcl_ros
  ap1_msgs
)

target_link_libraries(localization_node ${PCL_LIBRARIES})

add_executable(dead_reckoning_node src/dead_reckoning_node.cpp)
target_compile_features(dead_reckoning_node PRIVATE cxx_std_17)
ament_target_dependencies(dead_reckoning_node
  rclcpp
  sensor_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  ap1_msgs
)

add_executable(speed_to_twist_node src/speed_to_twist_node.cpp)
target_compile_features(speed_to_twist_node PRIVATE cxx_std_17)
ament_target_dependencies(speed_to_twist_node
  rclcpp
  geometry_msgs
  ap1_msgs
)

add_executable(ndt_tf_relay src/ndt_tf_relay.cpp)
ament_target_dependencies(ndt_tf_relay
  rclcpp geometry_msgs nav_msgs sensor_msgs std_srvs tf2 tf2_ros tf2_geometry_msgs
)

# NDT status -> P&C (ICD #14)
add_executable(ndt_health_node src/ndt_health_node.cpp)
ament_target_dependencies(ndt_health_node
  rclcpp diagnostic_msgs autoware_internal_debug_msgs
)

# Perception objects -> P&C (ICD #2 -> #10)
add_executable(object_relay_node src/object_relay_node.cpp)
ament_target_dependencies(object_relay_node
  rclcpp
  vision_msgs
)

# Fake perception publisher for testing object_relay_node by hand
add_executable(fake_perception_objects test/fake_perception_objects.cpp)
ament_target_dependencies(fake_perception_objects
  rclcpp
  vision_msgs
  ap1_msgs
)

install(TARGETS localization_node dead_reckoning_node speed_to_twist_node ndt_tf_relay ndt_health_node object_relay_node fake_perception_objects
  DESTINATION lib/${PROJECT_NAME}
)

# NDT bag test (ML-38): ros2 run ap1_localization ndt_bag_test
install(PROGRAMS scripts/ndt_bag_test.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME ndt_bag_test
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/ndt_stats.py scripts/ndt_bag_run.sh
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
