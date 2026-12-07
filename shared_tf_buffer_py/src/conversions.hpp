// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#ifndef SHARED_TF_BUFFER_PY__CONVERSIONS_HPP_
#define SHARED_TF_BUFFER_PY__CONVERSIONS_HPP_

#include <pybind11/pybind11.h>
#include <memory>
#include <tf2_ros/buffer.hpp>

namespace py = pybind11;
namespace shared_tf_buffer_py
{
using BufferBinding = py::class_<tf2_ros::Buffer, std::shared_ptr<tf2_ros::Buffer>>;
tf2::Duration duration(const py::object & value);
tf2::TimePoint time_point(const py::object & value);
py::object to_python(const geometry_msgs::msg::TransformStamped & transform);
geometry_msgs::msg::TransformStamped from_python(const py::object & value);
void translate_exception(std::exception_ptr error);
void bind_core_api(BufferBinding & buffer_type);
void bind_async_api(py::module_ & module);
}  // namespace shared_tf_buffer_py
#endif
