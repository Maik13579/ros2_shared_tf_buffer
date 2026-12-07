// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#ifndef SHARED_TF_BUFFER__RUNTIME_HPP_
#define SHARED_TF_BUFFER__RUNTIME_HPP_

#include "configuration.hpp"

#include <memory>
#include <thread>
#include <rclcpp/context.hpp>
#include <tf2_ros/buffer.hpp>

namespace shared_tf_buffer::detail
{
struct Runtime;

/// Owns the worker separately from the resources used by its callbacks.
class Owner
{
public:
  Owner(const Configuration & configuration, rclcpp::Context::SharedPtr context);
  ~Owner();
  Owner(const Owner &) = delete;
  Owner & operator=(const Owner &) = delete;
  tf2_ros::Buffer * buffer() const;

private:
  std::shared_ptr<Runtime> runtime_;
  std::thread worker_;
};
}  // namespace shared_tf_buffer::detail
#endif
