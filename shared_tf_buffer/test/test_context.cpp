// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include "environment.hpp"
#include "shared_tf_buffer/shared_tf_buffer.hpp"
#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>

TEST(Context, InitializesDefaultContextWithoutTakingOverApplicationShutdown)
{
  shared_tf_buffer_test::Environment environment;
  EXPECT_FALSE(rclcpp::ok());
  auto buffer = shared_tf_buffer::SharedTfBuffer::get();
  EXPECT_TRUE(rclcpp::ok());
  auto node = std::make_shared<rclcpp::Node>("context_observer");
  buffer.reset();
  EXPECT_TRUE(node->get_node_base_interface()->get_context()->is_valid());
  buffer = shared_tf_buffer::SharedTfBuffer::get();
  rclcpp::shutdown();
  EXPECT_THROW(shared_tf_buffer::SharedTfBuffer::get(), std::runtime_error);
  buffer.reset();
  node.reset();
}
