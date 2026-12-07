// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <tf2/exceptions.hpp>
#include "shared_tf_buffer/shared_tf_buffer.hpp"

namespace py = pybind11;
namespace
{
tf2::Duration duration(const py::object & value)
{
  if (value.is_none()) {return tf2::Duration::zero();}
  long double nanoseconds;
  if (py::hasattr(value, "nanoseconds")) {
    nanoseconds = value.attr("nanoseconds").cast<int64_t>();
  } else if (py::hasattr(value, "sec") && py::hasattr(value, "nanosec")) {
    const auto fraction = value.attr("nanosec").cast<int64_t>();
    if (fraction < 0 || fraction >= 1000000000) {
      throw py::value_error("nanosec must be in [0, 1000000000)");
    }
    nanoseconds = value.attr("sec").cast<int64_t>() * 1000000000.0L + fraction;
  } else {
    nanoseconds = value.cast<double>() * 1000000000.0L;
  }
  if (!std::isfinite(nanoseconds) || nanoseconds < 0 ||
    nanoseconds > static_cast<long double>(std::numeric_limits<int64_t>::max()))
  {
    throw py::value_error("time and timeout must be nonnegative and fit in nanoseconds");
  }
  return tf2::Duration(static_cast<int64_t>(nanoseconds));
}

tf2::TimePoint time_point(const py::object & value)
{
  return tf2::TimePoint(duration(value));
}

py::object to_python(const geometry_msgs::msg::TransformStamped & transform)
{
  auto result = py::module_::import("geometry_msgs.msg").attr("TransformStamped")();
  auto header = result.attr("header");
  header.attr("frame_id") = transform.header.frame_id;
  header.attr("stamp").attr("sec") = transform.header.stamp.sec;
  header.attr("stamp").attr("nanosec") = transform.header.stamp.nanosec;
  result.attr("child_frame_id") = transform.child_frame_id;
  auto translation = result.attr("transform").attr("translation");
  translation.attr("x") = transform.transform.translation.x;
  translation.attr("y") = transform.transform.translation.y;
  translation.attr("z") = transform.transform.translation.z;
  auto rotation = result.attr("transform").attr("rotation");
  rotation.attr("x") = transform.transform.rotation.x;
  rotation.attr("y") = transform.transform.rotation.y;
  rotation.attr("z") = transform.transform.rotation.z;
  rotation.attr("w") = transform.transform.rotation.w;
  return result;
}

geometry_msgs::msg::TransformStamped from_python(const py::object & value)
{
  geometry_msgs::msg::TransformStamped result;
  const auto header = value.attr("header");
  result.header.frame_id = header.attr("frame_id").cast<std::string>();
  result.header.stamp.sec = header.attr("stamp").attr("sec").cast<int32_t>();
  result.header.stamp.nanosec = header.attr("stamp").attr("nanosec").cast<uint32_t>();
  result.child_frame_id = value.attr("child_frame_id").cast<std::string>();
  const auto translation = value.attr("transform").attr("translation");
  result.transform.translation.x = translation.attr("x").cast<double>();
  result.transform.translation.y = translation.attr("y").cast<double>();
  result.transform.translation.z = translation.attr("z").cast<double>();
  const auto rotation = value.attr("transform").attr("rotation");
  result.transform.rotation.x = rotation.attr("x").cast<double>();
  result.transform.rotation.y = rotation.attr("y").cast<double>();
  result.transform.rotation.z = rotation.attr("z").cast<double>();
  result.transform.rotation.w = rotation.attr("w").cast<double>();
  return result;
}

void translate_exception(std::exception_ptr error)
{
  try {
    if (error) {std::rethrow_exception(error);}
  } catch (const tf2::LookupException & exception) {
    PyErr_SetString(py::module_::import("tf2_py").attr("LookupException").ptr(), exception.what());
  } catch (const tf2::ConnectivityException & exception) {
    PyErr_SetString(py::module_::import("tf2_py").attr("ConnectivityException").ptr(), exception.what());
  } catch (const tf2::ExtrapolationException & exception) {
    PyErr_SetString(py::module_::import("tf2_py").attr("ExtrapolationException").ptr(), exception.what());
  } catch (const tf2::InvalidArgumentException & exception) {
    PyErr_SetString(py::module_::import("tf2_py").attr("InvalidArgumentException").ptr(), exception.what());
  } catch (const tf2::TimeoutException & exception) {
    PyErr_SetString(py::module_::import("tf2_py").attr("TimeoutException").ptr(), exception.what());
  } catch (const tf2::TransformException & exception) {
    PyErr_SetString(py::module_::import("tf2_py").attr("TransformException").ptr(), exception.what());
  }
}
}  // namespace

PYBIND11_MODULE(_native, module)
{
  py::register_local_exception_translator(translate_exception);
  module.def("get", &shared_tf_buffer::SharedTfBuffer::get,
    py::call_guard<py::gil_scoped_release>());
  py::class_<tf2_ros::Buffer, std::shared_ptr<tf2_ros::Buffer>>(module, "Buffer")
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
}
