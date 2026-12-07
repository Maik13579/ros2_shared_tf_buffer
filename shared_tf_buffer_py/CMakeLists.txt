# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.16)
project(shared_tf_buffer_py VERSION 0.2.0)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development)
find_package(pybind11_vendor REQUIRED)
find_package(pybind11 REQUIRED)
find_package(shared_tf_buffer REQUIRED)
find_package(geometry_msgs REQUIRED)

ament_python_install_package(${PROJECT_NAME})
pybind11_add_module(_native src/bindings.cpp src/conversions.cpp src/core_api.cpp src/async_wait.cpp)
target_compile_features(_native PRIVATE cxx_std_17)
target_link_libraries(_native PRIVATE shared_tf_buffer::shared_tf_buffer ${geometry_msgs_TARGETS})
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(_native PRIVATE -Wall -Wextra -Wpedantic)
endif()
install(TARGETS _native LIBRARY DESTINATION "${PYTHON_INSTALL_DIR}/${PROJECT_NAME}")
install(FILES README.md ../LICENSE DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  add_library(test_cpp_consumer SHARED test/cpp_consumer.cpp)
  target_link_libraries(test_cpp_consumer PRIVATE shared_tf_buffer::shared_tf_buffer)
  ament_add_pytest_test(test_python test TIMEOUT 90
    ENV "ROS_DOMAIN_ID=173" "ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_logs"
    "SHARED_TF_CPP_CONSUMER=$<TARGET_FILE:test_cpp_consumer>")
endif()

ament_package()
