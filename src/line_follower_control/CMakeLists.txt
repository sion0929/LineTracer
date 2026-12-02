cmake_minimum_required(VERSION 3.8)
project(line_follower_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)                    # /imu (heading of frame O)
find_package(line_follower_interfaces REQUIRED)

add_library(control_core
  src/pure_pursuit.cpp
  src/rotate_pid.cpp
  src/safety_policy.cpp)
target_include_directories(control_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# local path controller core (docs/superpowers/specs/2026-12-02-local-path-control-design.md): no ROS headers
add_library(local_control
  src/local/geometry.cpp
  src/local/path_buffer.cpp
  src/local/speed_planner.cpp
  src/local/tracker.cpp)
target_include_directories(local_control PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(local_control PUBLIC cxx_std_17)

add_library(local_controller_node_lib src/local/local_path_controller_node.cpp)
target_link_libraries(local_controller_node_lib
  local_control rclcpp::rclcpp ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${std_msgs_TARGETS}
  ${sensor_msgs_TARGETS} ${line_follower_interfaces_TARGETS})

add_executable(local_path_controller src/local_path_controller_main.cpp)
target_link_libraries(local_path_controller local_controller_node_lib)

add_executable(motion_controller src/motion_controller_node.cpp)
target_link_libraries(motion_controller
  control_core rclcpp::rclcpp ${nav_msgs_TARGETS} ${line_follower_interfaces_TARGETS})

add_executable(safety_guard src/safety_guard_node.cpp)
target_link_libraries(safety_guard
  control_core rclcpp::rclcpp
  ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${line_follower_interfaces_TARGETS})

install(TARGETS control_core local_control local_controller_node_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib)
install(TARGETS motion_controller safety_guard local_path_controller DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_safety_policy test/test_safety_policy.cpp)
  target_link_libraries(test_safety_policy control_core)
  ament_add_gtest(test_local_geometry test/test_local_geometry.cpp)
  target_link_libraries(test_local_geometry local_control)
  ament_add_gtest(test_local_path_buffer test/test_local_path_buffer.cpp)
  target_link_libraries(test_local_path_buffer local_control)
  ament_add_gtest(test_local_speed test/test_local_speed.cpp)
  target_link_libraries(test_local_speed local_control)
  ament_add_gtest(test_local_tracker test/test_local_tracker.cpp)
  target_link_libraries(test_local_tracker local_control)
  ament_add_gtest(test_local_controller_node test/test_local_controller_node.cpp)
  target_link_libraries(test_local_controller_node local_controller_node_lib)
endif()

ament_package()
