// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#ifndef SHARED_TF_BUFFER_PY__ASYNC_WAIT_HPP_
#define SHARED_TF_BUFFER_PY__ASYNC_WAIT_HPP_

#include <array>
#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <tf2_ros/buffer.hpp>

namespace shared_tf_buffer_py
{
class WaitRequest;

// TF callbacks enqueue only native IDs; Python completion happens outside the TF executor.
class WaitQueue : public std::enable_shared_from_this<WaitQueue>
{
public:
  std::shared_ptr<WaitRequest> watch(
    std::shared_ptr<tf2_ros::Buffer> buffer, const std::string & target,
    tf2::TimePoint target_time, const std::string & source,
    tf2::TimePoint source_time, const std::string & fixed, bool full);
  void ready(uint64_t id);
  std::vector<uint64_t> wait();
  void close();

private:
  std::mutex mutex_;
  std::condition_variable condition_;
  std::vector<uint64_t> ready_;
  std::atomic<uint64_t> sequence_{0};
  bool closed_{false};
};

class WaitRequest : public std::enable_shared_from_this<WaitRequest>
{
public:
  WaitRequest(std::shared_ptr<tf2_ros::Buffer> buffer, std::weak_ptr<WaitQueue> queue,
    uint64_t id, const std::string & target, tf2::TimePoint target_time,
    const std::string & source, tf2::TimePoint source_time, const std::string & fixed, bool full);
  ~WaitRequest();
  void start();
  void cancel();
  uint64_t id() const {return id_;}
  geometry_msgs::msg::TransformStamped result();

private:
  void add(std::size_t leg, const std::string & target, const std::string & source,
    tf2::TimePoint time);
  void arrived(std::size_t leg, bool failed);
  std::mutex mutex_;
  std::shared_ptr<tf2_ros::Buffer> buffer_;
  std::weak_ptr<WaitQueue> queue_;
  const uint64_t id_;
  const std::string target_, source_, fixed_;
  const tf2::TimePoint target_time_, source_time_;
  const bool full_;
  std::array<tf2::TransformableRequestHandle, 2> handles_{};
  std::array<bool, 2> completed_{};
  std::size_t remaining_;
  bool finished_{false};
};
}  // namespace shared_tf_buffer_py
#endif
