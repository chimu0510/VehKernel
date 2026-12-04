# SPDX-License-Identifier: GPL-3.0-or-later
# Gain-scheduled discrete-time LQR path controller (Spec 0020, ADR-0029).
cmake_minimum_required(VERSION 3.22)
project(vehkernel_lqr_controller LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)

get_filename_component(VK_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../.. ABSOLUTE)

# Pure LQR math, path cusp segmentation, and velocity profiling core, free of rclcpp/Nav2
# so GoogleTest can verify control invariants directly without ROS2 runtime overhead.
add_library(vehkernel_lqr_controller_core STATIC src/lqr_core.cpp)
set_target_properties(vehkernel_lqr_controller_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(vehkernel_lqr_controller_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_options(vehkernel_lqr_controller_core PRIVATE -Wall -Wextra -Wshadow -Werror)

install(TARGETS vehkernel_lqr_controller_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

option(VK_CLANG_TIDY "Run clang-tidy on vehkernel_lqr_controller sources" OFF)
set(lqr_tidy_targets vehkernel_lqr_controller_core)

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
ament_export_libraries(vehkernel_lqr_controller_core)
ament_package()
