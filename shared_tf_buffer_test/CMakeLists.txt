# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.16)
project(shared_tf_buffer_test VERSION 0.1.0)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Threads REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(tf2_msgs REQUIRED)

add_library(benchmark_tf_publisher_component SHARED src/publisher.cpp)
target_compile_features(benchmark_tf_publisher_component PUBLIC cxx_std_17)
target_include_directories(benchmark_tf_publisher_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(benchmark_tf_publisher_component PUBLIC
  rclcpp::rclcpp rclcpp_components::component ${tf2_msgs_TARGETS})
rclcpp_components_register_nodes(benchmark_tf_publisher_component
  "shared_tf_buffer_test::Publisher")
add_executable(benchmark_tf_publisher src/publisher_main.cpp)
target_link_libraries(benchmark_tf_publisher PRIVATE
  benchmark_tf_publisher_component Threads::Threads)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(benchmark_tf_publisher_component PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_options(benchmark_tf_publisher PRIVATE -Wall -Wextra -Wpedantic)
endif()

ament_python_install_package(${PROJECT_NAME})
install(TARGETS benchmark_tf_publisher_component benchmark_tf_publisher
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(PROGRAMS scripts/benchmark_tf_buffer DESTINATION lib/${PROJECT_NAME})
install(FILES README.md ../LICENSE DESTINATION share/${PROJECT_NAME})
ament_package()
