# SPDX-License-Identifier: GPL-3.0-or-later
# Gain-scheduled discrete-time LQR path controller (Spec 0020, ADR-0029).
cmake_minimum_required(VERSION 3.22)
project(vehkernel_lqr_controller LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

get_filename_component(VK_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../.. ABSOLUTE)

# Pure LQR math, path cusp segmentation, and velocity profiling core, free of rclcpp/Nav2
# so GoogleTest can verify control invariants directly without ROS2 runtime overhead.
add_library(vehkernel_lqr_controller_core STATIC src/lqr_core.cpp)
set_target_properties(vehkernel_lqr_controller_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(vehkernel_lqr_controller_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_options(vehkernel_lqr_controller_core PRIVATE -Wall -Wextra -Wshadow -Werror)

add_library(vehkernel_lqr_controller_plugin SHARED src/lqr_controller.cpp)
target_include_directories(vehkernel_lqr_controller_plugin PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(vehkernel_lqr_controller_plugin vehkernel_lqr_controller_core)
ament_target_dependencies(vehkernel_lqr_controller_plugin
  geometry_msgs
  nav2_core
  nav2_costmap_2d
  nav2_util
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  std_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros)
target_compile_options(vehkernel_lqr_controller_plugin PRIVATE -Wall -Wextra -Wshadow -Werror)

pluginlib_export_plugin_description_file(nav2_core controller_plugin.xml)

install(TARGETS vehkernel_lqr_controller_core vehkernel_lqr_controller_plugin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(FILES controller_plugin.xml DESTINATION share/${PROJECT_NAME})

option(VK_CLANG_TIDY "Run clang-tidy on vehkernel_lqr_controller sources" OFF)
set(lqr_tidy_targets vehkernel_lqr_controller_core vehkernel_lqr_controller_plugin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_lqr_core test/test_lqr_core.cpp)
  target_link_libraries(test_lqr_core vehkernel_lqr_controller_core)
  target_compile_options(test_lqr_core PRIVATE -Wall -Wextra -Wshadow -Werror)
  list(APPEND lqr_tidy_targets test_lqr_core)
endif()

if(VK_CLANG_TIDY)
  find_program(VK_CLANG_TIDY_EXE clang-tidy REQUIRED)
  foreach(target IN LISTS lqr_tidy_targets)
    set_target_properties(${target} PROPERTIES CXX_CLANG_TIDY
      "${VK_CLANG_TIDY_EXE};--header-filter=.*/vehkernel_lqr_controller/(include|src|test)/.*;--config-file=${VK_ROOT}/.clang-tidy")
  endforeach()
endif()

ament_export_include_directories(include)
ament_export_libraries(vehkernel_lqr_controller_core vehkernel_lqr_controller_plugin)
ament_package()
