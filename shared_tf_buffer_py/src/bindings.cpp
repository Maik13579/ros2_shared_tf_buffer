// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include "conversions.hpp"
#include "shared_tf_buffer/shared_tf_buffer.hpp"

using namespace shared_tf_buffer_py;

PYBIND11_MODULE(_native, module)
{
  py::register_local_exception_translator(translate_exception);
  module.def("get", &shared_tf_buffer::SharedTfBuffer::get,
    py::call_guard<py::gil_scoped_release>());
  auto buffer_type = BufferBinding(module, "Buffer");
  buffer_type
  .def("lookup_transform", [](const tf2_ros::Buffer & buffer,
      const std::string & target, const std::string & source,
      const py::object & time, const py::object & timeout) {
      const auto stamp = time_point(time);
      const auto wait = duration(timeout);
      geometry_msgs::msg::TransformStamped result;
      {
        py::gil_scoped_release release;
        result = buffer.lookupTransform(target, source, stamp, wait);
      }
      return to_python(result);
    })
  .def("lookup_transform_full", [](const tf2_ros::Buffer & buffer,
      const std::string & target, const py::object & target_time,
      const std::string & source, const py::object & source_time,
      const std::string & fixed, const py::object & timeout) {
      const auto target_stamp = time_point(target_time);
      const auto source_stamp = time_point(source_time);
      const auto wait = duration(timeout);
      geometry_msgs::msg::TransformStamped result;
      {
        py::gil_scoped_release release;
        result = buffer.lookupTransform(target, target_stamp, source, source_stamp, fixed, wait);
      }
      return to_python(result);
    })
  .def("can_transform", [](const tf2_ros::Buffer & buffer,
      const std::string & target, const std::string & source,
      const py::object & time, const py::object & timeout) {
      const auto stamp = time_point(time);
      const auto wait = duration(timeout);
      std::string error;
      bool available;
      {
        py::gil_scoped_release release;
        available = buffer.canTransform(target, source, stamp, wait, &error);
      }
      return py::make_tuple(available, error);
    })
  .def("can_transform_full", [](const tf2_ros::Buffer & buffer,
      const std::string & target, const py::object & target_time,
      const std::string & source, const py::object & source_time,
      const std::string & fixed, const py::object & timeout) {
      const auto target_stamp = time_point(target_time);
      const auto source_stamp = time_point(source_time);
      const auto wait = duration(timeout);
      std::string error;
      bool available;
      {
        py::gil_scoped_release release;
        available = buffer.canTransform(target, target_stamp, source, source_stamp, fixed, wait, &error);
      }
      return py::make_tuple(available, error);
    })
  .def("set_transform", [](tf2_ros::Buffer & buffer, const py::object & transform,
      const std::string & authority, bool is_static) {
      const auto message = from_python(transform);
      py::gil_scoped_release release;
      return buffer.setTransform(message, authority, is_static);
    })
  .def("clear", [](tf2_ros::Buffer & buffer) {
      py::gil_scoped_release release;
      buffer.clear();
    })
  .def("all_frames_as_yaml", [](const tf2_ros::Buffer & buffer) {
      py::gil_scoped_release release;
      return buffer.allFramesAsYAML();
    });
  bind_core_api(buffer_type);
  bind_async_api(module);
}
