// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include "shared_tf_buffer/shared_tf_buffer.hpp"

#include "configuration.hpp"
#include "runtime.hpp"

#include <mutex>
#include <rclcpp/contexts/default_context.hpp>

namespace shared_tf_buffer
{
std::shared_ptr<tf2_ros::Buffer> SharedTfBuffer::get()
{
  // This registry lives in one shared library, rather than in each consumer DSO.
  static std::mutex mutex;
  static std::weak_ptr<detail::Owner> instance;
  std::shared_ptr<detail::Owner> owner;
  {
    std::lock_guard<std::mutex> lock(mutex);
    owner = instance.lock();
    if (!owner) {
      const auto configuration = detail::Configuration::from_environment();
      auto context = rclcpp::contexts::get_global_default_context();
      if (!context->is_valid()) {context->init(0, nullptr);}
      owner = std::make_shared<detail::Owner>(configuration, std::move(context));
      instance = owner;
    }
  }
  // Error handling and final release must run outside the registry lock.
  return std::shared_ptr<tf2_ros::Buffer>(owner, owner->buffer());
}
}  // namespace shared_tf_buffer
