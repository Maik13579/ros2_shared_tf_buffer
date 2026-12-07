// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include "conversions.hpp"

#include <pybind11/stl.h>
#include <array>
#include <string>
#include <vector>
#include <tf2/exceptions.hpp>
#include <tf2/LinearMath/Vector3.hpp>

namespace shared_tf_buffer_py
{
namespace
{
py::tuple velocity_tuple(const geometry_msgs::msg::VelocityStamped & value)
{
  return py::make_tuple(
    py::make_tuple(value.velocity.linear.x, value.velocity.linear.y, value.velocity.linear.z),
    py::make_tuple(value.velocity.angular.x, value.velocity.angular.y, value.velocity.angular.z));
}
}  // namespace

void bind_core_api(BufferBinding & buffer_type)
{
  buffer_type
  .def("can_transform_core", [](const tf2_ros::Buffer & buffer,
      const std::string & target, const std::string & source, const py::object & time) {
      const auto stamp = time_point(time);
      std::string error;
      bool available;
      {
        py::gil_scoped_release release;
        available = static_cast<const tf2::BufferCore &>(buffer).canTransform(
          target, source, stamp, &error);
      }
      return py::make_tuple(available, error);
    })
  .def("can_transform_full_core", [](const tf2_ros::Buffer & buffer,
      const std::string & target, const py::object & target_time,
      const std::string & source, const py::object & source_time, const std::string & fixed) {
      const auto target_stamp = time_point(target_time);
      const auto source_stamp = time_point(source_time);
      std::string error;
      bool available;
      {
        py::gil_scoped_release release;
        available = static_cast<const tf2::BufferCore &>(buffer).canTransform(
          target, target_stamp, source, source_stamp, fixed, &error);
      }
      return py::make_tuple(available, error);
    })
  .def("all_frames_as_string", [](const tf2_ros::Buffer & buffer) {
      py::gil_scoped_release release;
      return buffer.allFramesAsString();
    })
  .def("_frameExists", &tf2_ros::Buffer::_frameExists, py::call_guard<py::gil_scoped_release>())
  .def("_getFrameStrings", [](const tf2_ros::Buffer & buffer) {
      py::gil_scoped_release release;
      std::vector<std::string> frames;
      buffer._getFrameStrings(frames);
      return frames;
    })
  .def("_allFramesAsDot", [](const tf2_ros::Buffer & buffer, const py::object & time) {
      const auto stamp = time_point(time);
      py::gil_scoped_release release;
      return buffer._allFramesAsDot(stamp);
    })
  .def("_chain", [](const tf2_ros::Buffer & buffer,
      const std::string & target, const py::object & target_time,
      const std::string & source, const py::object & source_time, const std::string & fixed) {
      const auto target_stamp = time_point(target_time);
      const auto source_stamp = time_point(source_time);
      py::gil_scoped_release release;
      std::vector<std::string> frames;
      buffer._chainAsVector(target, target_stamp, source, source_stamp, fixed, frames);
      return frames;
    })
  .def("get_latest_common_time", [](const tf2_ros::Buffer & buffer,
      const std::string & target, const std::string & source) {
      tf2::TimePoint stamp;
      {
        py::gil_scoped_release release;
        const auto target_id = buffer._validateFrameId("get_latest_common_time", target);
        const auto source_id = buffer._validateFrameId("get_latest_common_time", source);
        std::string error;
        if (buffer._getLatestCommonTime(target_id, source_id, stamp, &error) !=
          tf2::TF2Error::TF2_NO_ERROR)
        {
          throw tf2::TransformException(error);
        }
      }
      return py::module_::import("rclpy.time").attr("Time")(
        py::arg("nanoseconds") = stamp.time_since_epoch().count());
    })
  .def("lookupVelocityCore", [](const tf2_ros::Buffer & buffer,
      const std::string & tracking, const std::string & observation,
      const py::object & time, const py::object & averaging) {
      const auto stamp = time_point(time);
      const auto interval = duration(averaging);
      geometry_msgs::msg::VelocityStamped velocity;
      {
        py::gil_scoped_release release;
        velocity = buffer.lookupVelocity(tracking, observation, stamp, interval);
      }
      return velocity_tuple(velocity);
    })
  .def("lookupVelocityFullCore", [](const tf2_ros::Buffer & buffer,
      const std::string & tracking, const std::string & observation, const std::string & reference,
      const std::array<double, 3> & point, const std::string & point_frame,
      const py::object & time, const py::object & averaging) {
      const auto stamp = time_point(time);
      const auto interval = duration(averaging);
      geometry_msgs::msg::VelocityStamped velocity;
      {
        py::gil_scoped_release release;
        velocity = buffer.lookupVelocity(tracking, observation, reference,
          tf2::Vector3(point[0], point[1], point[2]), point_frame, stamp, interval);
      }
      return velocity_tuple(velocity);
    });
}
}  // namespace shared_tf_buffer_py
