// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#ifndef SHARED_TF_BUFFER_TEST__PUBLISHER_HPP_
#define SHARED_TF_BUFFER_TEST__PUBLISHER_HPP_

#include <atomic>
#include <cstdint>
#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

namespace shared_tf_buffer_test
{
class Publisher : public rclcpp::Node
{
public:
  explicit Publisher(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  uint64_t published() const {return published_.load();}
  std::size_t subscribers() const {return publisher_->get_subscription_count();}

private:
  void publish();
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  tf2_msgs::msg::TFMessage message_;
  std::atomic<uint64_t> published_{0};
};
}  // namespace shared_tf_buffer_test
#endif
