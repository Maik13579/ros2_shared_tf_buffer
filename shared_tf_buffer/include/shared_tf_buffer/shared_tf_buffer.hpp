// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#ifndef SHARED_TF_BUFFER__SHARED_TF_BUFFER_HPP_
#define SHARED_TF_BUFFER__SHARED_TF_BUFFER_HPP_

#include <memory>
#include <tf2_ros/buffer.hpp>

namespace shared_tf_buffer
{
/// Acquire a process-wide TF buffer and its privately owned C++ runtime.
class SharedTfBuffer
{
public:
  /// The returned pointer keeps the node, listener, timers, and executor alive.
  /**
   * Environment settings are read when creating a new instance. All callers share
   * it until the last strong reference is released. Uses the default rclcpp context,
   * initializing it if necessary; releasing the buffer never shuts that context down.
   * Callers must not replace its timer interface or dedicated-thread setting.
   * Mutations such as clear() affect every consumer.
   */
  static std::shared_ptr<tf2_ros::Buffer> get();

private:
  SharedTfBuffer() = delete;
};
}  // namespace shared_tf_buffer
#endif
