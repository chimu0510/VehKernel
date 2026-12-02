# SPDX-License-Identifier: GPL-3.0-or-later
# Polygon-aware Nav2 recovery behavior plugins (ADR-0029).
cmake_minimum_required(VERSION 3.22)
project(vehkernel_nav_behaviors LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_behaviors REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_util REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

get_filename_component(VK_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../.. ABSOLUTE)

# Pure escape trajectory planner, free of rclcpp/Nav2 so gtest can cover geometry directly.
add_library(vehkernel_nav_behaviors_core STATIC src/escape_planner.cpp)
set_target_properties(vehkernel_nav_behaviors_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(vehkernel_nav_behaviors_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_options(vehkernel_nav_behaviors_core PRIVATE -Wall -Wextra -Wshadow -Werror)

add_library(vehkernel_escape_obstacle_behavior SHARED src/escape_obstacle.cpp)
target_include_directories(vehkernel_escape_obstacle_behavior PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(vehkernel_escape_obstacle_behavior vehkernel_nav_behaviors_core)
ament_target_dependencies(vehkernel_escape_obstacle_behavior
  geometry_msgs
  nav2_behaviors
  nav2_core
  nav2_costmap_2d
  nav2_msgs
  nav2_util
  pluginlib
  rclcpp
  rclcpp_lifecycle
  tf2
  tf2_geometry_msgs
  tf2_ros)
target_compile_options(vehkernel_escape_obstacle_behavior PRIVATE -Wall -Wextra -Wshadow -Werror)

pluginlib_export_plugin_description_file(nav2_core behavior_plugin.xml)

install(TARGETS vehkernel_escape_obstacle_behavior
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(FILES behavior_plugin.xml DESTINATION share/${PROJECT_NAME})

option(VK_CLANG_TIDY "Run clang-tidy on vehkernel_nav_behaviors sources" OFF)
set(behaviors_tidy_targets vehkernel_nav_behaviors_core vehkernel_escape_obstacle_behavior)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_escape_planner test/test_escape_planner.cpp)
  target_link_libraries(test_escape_planner vehkernel_nav_behaviors_core)
  target_compile_options(test_escape_planner PRIVATE -Wall -Wextra -Wshadow -Werror)
  list(APPEND behaviors_tidy_targets test_escape_planner)
endif()

if(VK_CLANG_TIDY)
  find_program(VK_CLANG_TIDY_EXE clang-tidy REQUIRED)
  foreach(target IN LISTS behaviors_tidy_targets)
    set_target_properties(${target} PROPERTIES CXX_CLANG_TIDY
      "${VK_CLANG_TIDY_EXE};--header-filter=.*/vehkernel_nav_behaviors/(include|src|test)/.*;--config-file=${VK_ROOT}/.clang-tidy")
  endforeach()
endif()

ament_export_include_directories(include)
ament_export_libraries(vehkernel_escape_obstacle_behavior)
ament_package()
