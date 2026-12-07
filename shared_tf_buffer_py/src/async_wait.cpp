// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include "async_wait.hpp"
#include "conversions.hpp"

#include <pybind11/stl.h>
#include <limits>
#include <stdexcept>
#include <utility>

namespace shared_tf_buffer_py
{
std::shared_ptr<WaitRequest> WaitQueue::watch(
  std::shared_ptr<tf2_ros::Buffer> buffer, const std::string & target,
  tf2::TimePoint target_time, const std::string & source,
  tf2::TimePoint source_time, const std::string & fixed, bool full)
{
  auto request = std::make_shared<WaitRequest>(std::move(buffer), weak_from_this(),
      ++sequence_, target, target_time, source, source_time, fixed, full);
  request->start();
  return request;
}

void WaitQueue::ready(uint64_t id)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!closed_) {
    ready_.push_back(id);
    condition_.notify_one();
  }
}

std::vector<uint64_t> WaitQueue::wait()
{
  std::unique_lock<std::mutex> lock(mutex_);
  condition_.wait(lock, [&]() {return closed_ || !ready_.empty();});
  return std::exchange(ready_, {});
}

void WaitQueue::close()
{
  std::lock_guard<std::mutex> lock(mutex_);
  closed_ = true;
  condition_.notify_all();
}

WaitRequest::WaitRequest(
  std::shared_ptr<tf2_ros::Buffer> buffer, std::weak_ptr<WaitQueue> queue, uint64_t id,
  const std::string & target, tf2::TimePoint target_time,
  const std::string & source, tf2::TimePoint source_time, const std::string & fixed, bool full)
: buffer_(std::move(buffer)), queue_(std::move(queue)), id_(id),
  target_(target), source_(source), fixed_(fixed), target_time_(target_time),
  source_time_(source_time), full_(full), remaining_(full ? 2 : 1)
{}

WaitRequest::~WaitRequest() {cancel();}

void WaitRequest::start()
{
  if (full_) {
    add(0, target_, fixed_, target_time_);
    add(1, fixed_, source_, source_time_);
  } else {
    add(0, target_, source_, target_time_);
  }
}

void WaitRequest::add(std::size_t leg, const std::string & target,
  const std::string & source, tf2::TimePoint time)
{
  std::shared_ptr<tf2_ros::Buffer> buffer;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (finished_) {return;}
    buffer = buffer_;
  }
  const auto weak = weak_from_this();
  const auto handle = buffer->addTransformableRequest(
    [weak, leg](auto, const auto &, const auto &, auto, tf2::TransformableResult result) {
      if (auto request = weak.lock()) {request->arrived(leg, result != tf2::TransformAvailable);}
    }, target, source, time);
  if (handle == 0 || handle == std::numeric_limits<uint64_t>::max()) {
    arrived(leg, handle != 0);
    return;
  }
  bool cancel_handle;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    cancel_handle = finished_ && !completed_[leg];
    // Completion can race the return from addTransformableRequest().
    if (!finished_ && !completed_[leg]) {handles_[leg] = handle;}
  }
  if (cancel_handle) {buffer->cancelTransformableRequest(handle);}
}

void WaitRequest::arrived(std::size_t leg, bool failed)
{
  bool notify = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (finished_ || completed_[leg]) {return;}
    completed_[leg] = true;
    handles_[leg] = 0;
    if (failed || --remaining_ == 0) {
      finished_ = true;
      notify = true;
    }
  }
  if (notify) {
    if (auto queue = queue_.lock()) {queue->ready(id_);}
  }
}

void WaitRequest::cancel()
{
  std::shared_ptr<tf2_ros::Buffer> buffer;
  std::array<tf2::TransformableRequestHandle, 2> handles;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    finished_ = true;
    buffer = std::move(buffer_);
    handles = std::exchange(handles_, {});
  }
  if (buffer) {
    for (auto handle : handles) {
      if (handle) {buffer->cancelTransformableRequest(handle);}
    }
  }
}

geometry_msgs::msg::TransformStamped WaitRequest::result()
{
  std::shared_ptr<tf2_ros::Buffer> buffer;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    buffer = buffer_;
  }
  if (!buffer) {throw std::runtime_error("Transform wait was cancelled");}
  return full_ ? buffer->lookupTransform(target_, target_time_, source_, source_time_, fixed_) :
         buffer->lookupTransform(target_, source_, target_time_);
}

void bind_async_api(py::module_ & module)
{
  py::class_<WaitRequest, std::shared_ptr<WaitRequest>>(module, "WaitRequest")
  .def_property_readonly("id", &WaitRequest::id)
  .def("cancel", &WaitRequest::cancel, py::call_guard<py::gil_scoped_release>())
  .def("result", [](WaitRequest & request) {
      geometry_msgs::msg::TransformStamped result;
      {py::gil_scoped_release release; result = request.result();}
      return to_python(result);
    });
  py::class_<WaitQueue, std::shared_ptr<WaitQueue>>(module, "WaitQueue")
  .def(py::init<>())
  .def("wait", &WaitQueue::wait, py::call_guard<py::gil_scoped_release>())
  .def("close", &WaitQueue::close, py::call_guard<py::gil_scoped_release>())
  .def("watch", [](WaitQueue & queue, std::shared_ptr<tf2_ros::Buffer> buffer,
      const std::string & target, const std::string & source, const py::object & time) {
      const auto stamp = time_point(time);
      py::gil_scoped_release release;
      return queue.watch(std::move(buffer), target, stamp, source, stamp, "", false);
    })
  .def("watch_full", [](WaitQueue & queue, std::shared_ptr<tf2_ros::Buffer> buffer,
      const std::string & target, const py::object & target_time,
      const std::string & source, const py::object & source_time, const std::string & fixed) {
      const auto target_stamp = time_point(target_time);
      const auto source_stamp = time_point(source_time);
      py::gil_scoped_release release;
      return queue.watch(std::move(buffer), target, target_stamp, source, source_stamp, fixed, true);
    });
}
}  // namespace shared_tf_buffer_py
