cmake_minimum_required(VERSION 3.8)
project(ap1_control)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(ap1_msgs REQUIRED)

# Pure C++20 control core (zero rclcpp / tf2_ros dependencies)
add_library(ap1_control_core STATIC
  src/control_config.cpp
  src/trajectory_sampler.cpp
  src/lateral_controller.cpp
  src/longitudinal_controller.cpp
  src/trajectory_tracker.cpp
)
target_include_directories(ap1_control_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# Thin ROS 2 adapter library (shared between control_node executable and tests)
add_library(ap1_control_node_lib STATIC
  src/control_node.cpp
)
target_link_libraries(ap1_control_node_lib PUBLIC ap1_control_core)
target_include_directories(ap1_control_node_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(ap1_control_node_lib PUBLIC
  rclcpp
  std_msgs
  geometry_msgs
  diagnostic_msgs
  tf2
  tf2_ros
  ap1_msgs
)

# Executables
add_executable(control_node
  src/main.cpp
)
target_link_libraries(control_node PRIVATE ap1_control_node_lib)

add_executable(synthetic_actuation_feedback_node
  src/synthetic_actuation_feedback_node.cpp
)
target_include_directories(synthetic_actuation_feedback_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(synthetic_actuation_feedback_node
  rclcpp
  ap1_msgs
)

# Install libraries, executables, headers, and config
install(TARGETS
  ap1_control_core
  ap1_control_node_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  control_node
  synthetic_actuation_feedback_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(rosgraph_msgs REQUIRED)

  ament_add_gtest(test_smoke test/test_smoke.cpp)
  target_link_libraries(test_smoke ap1_control_core)

  ament_add_gtest(test_control_config test/test_control_config.cpp)
  target_link_libraries(test_control_config ap1_control_core)

  ament_add_gtest(test_trajectory_sampler test/test_trajectory_sampler.cpp)
  target_link_libraries(test_trajectory_sampler ap1_control_core)

  ament_add_gtest(test_lateral_longitudinal test/test_lateral_longitudinal.cpp)
  target_link_libraries(test_lateral_longitudinal ap1_control_core)

  ament_add_gtest(test_trajectory_tracker_sim test/test_trajectory_tracker_sim.cpp)
  target_link_libraries(test_trajectory_tracker_sim ap1_control_core)

  ament_add_gtest(test_control_node test/test_control_node.cpp)
  target_link_libraries(test_control_node ap1_control_node_lib)
  ament_target_dependencies(test_control_node
    rclcpp
    geometry_msgs
    diagnostic_msgs
    rosgraph_msgs
    tf2_ros
    ap1_msgs
  )
endif()

ament_package()
