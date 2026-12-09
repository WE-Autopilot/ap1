cmake_minimum_required(VERSION 3.8)
project(ap1_planning)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(ap1_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(tinyxml2_vendor REQUIRED)
find_package(TinyXML2 REQUIRED)
find_package(lanelet2_core REQUIRED)
find_package(lanelet2_io REQUIRED)
find_package(lanelet2_projection REQUIRED)
find_package(lanelet2_traffic_rules REQUIRED)
find_package(lanelet2_routing REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(ap1_planning_map
  src/map/map_bundle_config.cpp
  src/map/lanelet_map_loader.cpp
  src/map/map_query.cpp
)
target_include_directories(ap1_planning_map PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_compile_features(ap1_planning_map PUBLIC cxx_std_17)
ament_target_dependencies(ap1_planning_map PUBLIC
  lanelet2_core
  lanelet2_io
  lanelet2_projection
  lanelet2_traffic_rules
  lanelet2_routing
)
target_link_libraries(ap1_planning_map PUBLIC
  yaml-cpp::yaml-cpp
)

add_library(ap1_planning_routing
  src/routing/router_config.cpp
  src/routing/localization_guard.cpp
  src/routing/lanelet_router.cpp
  src/routing/route_tracker.cpp
  src/routing/mission_state_machine.cpp
)
target_include_directories(ap1_planning_routing PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_compile_features(ap1_planning_routing PUBLIC cxx_std_17)
target_link_libraries(ap1_planning_routing PUBLIC
  ap1_planning_map
)

add_executable(global_router_node
  src/routing/global_router_node.cpp
  src/routing/global_router_main.cpp
)
target_include_directories(global_router_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_compile_features(global_router_node PUBLIC cxx_std_17)
ament_target_dependencies(global_router_node
  rclcpp
  geometry_msgs
  ap1_msgs
)
target_link_libraries(global_router_node
  ap1_planning_routing
)

add_library(ap1_planning_trajectory
  src/trajectory/trajectory_config.cpp
  src/trajectory/geometry_2d.cpp
  src/trajectory/path_smoother.cpp
  src/trajectory/velocity_profiler.cpp
  src/trajectory/trajectory_validator.cpp
  src/trajectory/fallback_supervisor.cpp
)
target_include_directories(ap1_planning_trajectory PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_compile_features(ap1_planning_trajectory PUBLIC cxx_std_17)
target_link_libraries(ap1_planning_trajectory PUBLIC
  ap1_planning_map
  ap1_planning_routing
)

add_executable(trajectory_node
  src/trajectory/trajectory_node.cpp
  src/trajectory/trajectory_main.cpp
)
target_include_directories(trajectory_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_compile_features(trajectory_node PUBLIC cxx_std_17)
ament_target_dependencies(trajectory_node
  rclcpp
  geometry_msgs
  ap1_msgs
  tf2
  tf2_ros
  vision_msgs
  diagnostic_msgs
)
target_link_libraries(trajectory_node
  ap1_planning_trajectory
)

add_executable(planner_node
  src/behaviours.cpp
  src/event_generator.cpp
  src/frames.cpp
  src/fsm.cpp
  src/main.cpp
  src/math_utils.cpp
  src/planner_node.cpp
  src/waypoint_utils.cpp
  src/util/osm_parser.cpp
)

target_include_directories(planner_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src/util>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_compile_features(planner_node PUBLIC cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(
  planner_node
  rclcpp
  std_msgs
  geometry_msgs
  ap1_msgs
)
target_link_libraries(planner_node
  tinyxml2::tinyxml2
)

install(TARGETS
  ap1_planning_map
  ap1_planning_routing
  ap1_planning_trajectory
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(TARGETS
  planner_node
  global_router_node
  trajectory_node
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/plant2_node
  scripts/planning_viz_node
  DESTINATION lib/${PROJECT_NAME}
)

# copy the config and launch dirs over as well
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_python_install_package(${PROJECT_NAME})

if(BUILD_TESTING)
  # disable linting for now bc uncrustify style checks conflict with my clang configs
  # use the clang-format file to format your code
  find_package(ament_cmake_gtest REQUIRED)
  find_package(rosgraph_msgs REQUIRED)

  ament_add_gtest(test_osm_parser
    test/test_osm_parser.cpp
    src/util/osm_parser.cpp
  )
  target_compile_features(test_osm_parser PRIVATE cxx_std_17)
  target_include_directories(test_osm_parser PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/util
  )
  target_link_libraries(test_osm_parser
    tinyxml2::tinyxml2
  )
  target_compile_definitions(test_osm_parser PRIVATE
    TEST_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures"
  )
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_gtest(test_map_bundle_config test/test_map_bundle_config.cpp)
  target_link_libraries(test_map_bundle_config ap1_planning_map)
  target_compile_definitions(test_map_bundle_config PRIVATE
    TEST_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures"
  )

  ament_add_gtest(test_lanelet_map_loader test/test_lanelet_map_loader.cpp)
  target_link_libraries(test_lanelet_map_loader ap1_planning_map)
  target_compile_definitions(test_lanelet_map_loader PRIVATE
    TEST_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures"
  )

  ament_add_gtest(test_map_query test/test_map_query.cpp)
  target_link_libraries(test_map_query ap1_planning_map)
  target_compile_definitions(test_map_query PRIVATE
    TEST_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures"
  )

  ament_add_gtest(test_localization_guard test/test_localization_guard.cpp)
  target_link_libraries(test_localization_guard ap1_planning_routing)

  ament_add_gtest(test_lanelet_router test/test_lanelet_router.cpp)
  target_link_libraries(test_lanelet_router ap1_planning_routing)
  target_compile_definitions(test_lanelet_router PRIVATE
    TEST_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures"
  )

  ament_add_gtest(test_route_tracker test/test_route_tracker.cpp)
  target_link_libraries(test_route_tracker ap1_planning_routing)

  ament_add_gtest(test_mission_state_machine test/test_mission_state_machine.cpp)
  target_link_libraries(test_mission_state_machine ap1_planning_routing)
  target_compile_definitions(test_mission_state_machine PRIVATE
    TEST_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures"
  )

  ament_add_gtest(test_global_router_node
    test/test_global_router_node.cpp
    src/routing/global_router_node.cpp
  )
  ament_target_dependencies(test_global_router_node
    rclcpp
    geometry_msgs
    rosgraph_msgs
    ap1_msgs
  )
  target_link_libraries(test_global_router_node ap1_planning_routing)
  target_compile_definitions(test_global_router_node PRIVATE
    TEST_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures"
  )

  ament_add_gtest(test_path_smoother test/test_path_smoother.cpp)
  target_link_libraries(test_path_smoother ap1_planning_trajectory)

  ament_add_gtest(test_velocity_profiler test/test_velocity_profiler.cpp)
  target_link_libraries(test_velocity_profiler ap1_planning_trajectory)
  target_compile_definitions(test_velocity_profiler PRIVATE
    TEST_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures"
  )

  ament_add_gtest(test_trajectory_validator test/test_trajectory_validator.cpp)
  target_link_libraries(test_trajectory_validator ap1_planning_trajectory)
  target_compile_definitions(test_trajectory_validator PRIVATE
    TEST_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures"
  )

  ament_add_gtest(test_fallback_supervisor test/test_fallback_supervisor.cpp)
  target_link_libraries(test_fallback_supervisor ap1_planning_trajectory)
  target_compile_definitions(test_fallback_supervisor PRIVATE
    TEST_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures"
  )

  ament_add_gtest(test_trajectory_adversarial test/test_trajectory_adversarial.cpp)
  target_link_libraries(test_trajectory_adversarial ap1_planning_trajectory)
  target_compile_definitions(test_trajectory_adversarial PRIVATE
    TEST_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures"
  )

  ament_add_gtest(test_trajectory_node
    test/test_trajectory_node.cpp
    src/trajectory/trajectory_node.cpp
  )
  ament_target_dependencies(test_trajectory_node
    rclcpp
    geometry_msgs
    ap1_msgs
    tf2
    tf2_ros
    vision_msgs
    diagnostic_msgs
  )
  target_link_libraries(test_trajectory_node ap1_planning_trajectory)
  target_compile_definitions(test_trajectory_node PRIVATE
    TEST_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures"
  )

  ament_add_gtest(test_planning_interfaces test/test_planning_interfaces.cpp)
  ament_target_dependencies(test_planning_interfaces rclcpp ap1_msgs geometry_msgs)
  ament_add_pytest_test(test_planning_interfaces_python test/test_planning_interfaces.py)
  ament_add_pytest_test(test_plant2_probe test/test_plant2_probe.py)
  ament_add_pytest_test(test_map_bundle test/test_map_bundle.py)
  ament_add_pytest_test(test_lanelet2_map_view test/test_lanelet2_map_view.py)
  ament_add_pytest_test(test_plant2_frames test/test_plant2_frames.py)
  ament_add_pytest_test(test_plant2_encoders test/test_plant2_encoders.py)
  ament_add_pytest_test(test_plant2_bev_rasterizer test/test_plant2_bev_rasterizer.py)
  ament_add_pytest_test(test_plant2_adapter test/test_plant2_adapter.py)
  ament_add_pytest_test(test_plant2_proposer test/test_plant2_proposer.py)
  ament_add_pytest_test(test_plant2_node test/test_plant2_node.py)
  ament_add_pytest_test(test_planning_viz test/test_planning_viz.py)
endif()

ament_package()
