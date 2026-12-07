# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.16)
project(shared_tf_buffer VERSION 0.2.0)

find_package(ament_cmake REQUIRED)
find_package(Threads REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/configuration.cpp src/runtime.cpp src/shared_tf_buffer.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} PUBLIC
  rclcpp::rclcpp tf2::tf2 tf2_ros::tf2_ros PRIVATE Threads::Threads ${tf2_msgs_TARGETS})
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)
endif()

install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(FILES README.md ../LICENSE DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(rosgraph_msgs REQUIRED)
  find_package(message_filters REQUIRED)
  foreach(consumer IN ITEMS a b)
    add_library(test_consumer_${consumer} SHARED test/consumer.cpp)
    target_compile_definitions(test_consumer_${consumer} PRIVATE
      SHARED_TF_CONSUMER=consumer_${consumer})
    target_link_libraries(test_consumer_${consumer} PRIVATE ${PROJECT_NAME})
  endforeach()
  ament_add_gtest(test_shared_tf_buffer
    test/test_registry.cpp test/test_reception.cpp test/test_lifetime.cpp
    test/test_message_filter.cpp TIMEOUT 120)
  target_link_libraries(test_shared_tf_buffer ${PROJECT_NAME}
    test_consumer_a test_consumer_b message_filters::message_filters
    ${geometry_msgs_TARGETS} ${tf2_msgs_TARGETS} ${rosgraph_msgs_TARGETS})
  ament_add_gtest(test_configuration test/test_configuration.cpp TIMEOUT 30)
  target_include_directories(test_configuration PRIVATE src)
  target_link_libraries(test_configuration ${PROJECT_NAME})
  ament_add_gtest(test_context test/test_context.cpp TIMEOUT 30)
  target_link_libraries(test_context ${PROJECT_NAME})
  set_tests_properties(test_shared_tf_buffer PROPERTIES ENVIRONMENT
    "ROS_DOMAIN_ID=171;ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_logs")
  set_tests_properties(test_context PROPERTIES ENVIRONMENT
    "ROS_DOMAIN_ID=172;ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_logs")
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET NAMESPACE shared_tf_buffer::)
ament_export_dependencies(rclcpp tf2 tf2_ros)
ament_package()
