// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include "shared_tf_buffer_test/publisher.hpp"

#include <chrono>
#include <cmath>
#include <functional>
#include <stdexcept>
#include <string>
#include <rclcpp_components/register_node_macro.hpp>

namespace shared_tf_buffer_test
{
Publisher::Publisher(const rclcpp::NodeOptions & options)
: Node("tf_benchmark_publisher", options)
{
  const auto rate = declare_parameter<double>("benchmark.rate_hz", 100.0);
  const auto count = declare_parameter<int64_t>("benchmark.transforms_per_message", 32);
  const auto topic = declare_parameter<std::string>("benchmark.topic", "/tf_benchmark/tf");
  if (!std::isfinite(rate) || rate <= 0.0 || rate > 1000000.0 || count < 1 || count > 10000) {
    throw std::invalid_argument("rate must be in (0, 1000000] and transforms in [1, 10000]");
  }
  publisher_ = create_publisher<tf2_msgs::msg::TFMessage>(topic, rclcpp::QoS(100));
  message_.transforms.resize(static_cast<std::size_t>(count));
  for (std::size_t i = 0; i < message_.transforms.size(); ++i) {
    auto & transform = message_.transforms[i];
    transform.header.frame_id = "map";
    transform.child_frame_id = "frame_" + std::to_string(i);
    transform.transform.translation.y = static_cast<double>(i);
    transform.transform.rotation.w = 1.0;
  }
  timer_ = create_wall_timer(std::chrono::nanoseconds(static_cast<int64_t>(1e9 / rate)),
      std::bind(&Publisher::publish, this));
}

void Publisher::publish()
{
  const auto sequence = published_.load() + 1;
  const auto stamp = now();
  for (auto & transform : message_.transforms) {
    transform.header.stamp = stamp;
    transform.transform.translation.x = static_cast<double>(sequence);
  }
  publisher_->publish(message_);
  published_.store(sequence);
}
}  // namespace shared_tf_buffer_test

RCLCPP_COMPONENTS_REGISTER_NODE(shared_tf_buffer_test::Publisher)
