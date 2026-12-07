// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include "fixture.hpp"
#include <rosgraph_msgs/msg/clock.hpp>
#include <tf2/exceptions.hpp>

namespace shared_tf_buffer_test
{
TEST_F(BufferTest, ReceivesDynamicAndStaticTransformsOnItsOwnExecutor)
{
  buffer_ = SharedTfBuffer::get();
  auto dynamic = publisher();
  auto fixed = publisher(true);
  wait([&]() {return dynamic->get_subscription_count() == 1 && fixed->get_subscription_count() == 1;});
  publish(dynamic, transform("map", "base", 1));
  publish(fixed, transform("base", "laser", 2));
  available("map", "laser");
  EXPECT_DOUBLE_EQ(buffer_->lookupTransform("map", "laser", tf2::TimePointZero).transform.translation.x, 3);
}

TEST_F(BufferTest, ReceivesRetainedStaticTransformsAndLaterUpdates)
{
  auto fixed = publisher(true);
  publish(fixed, transform("base", "laser", 2));
  buffer_ = SharedTfBuffer::get();
  available("base", "laser");
  EXPECT_DOUBLE_EQ(buffer_->lookupTransform("base", "laser", tf2::TimePointZero).transform.translation.x, 2);
  publish(fixed, transform("base", "laser", 4));
  wait([&]() {
      return buffer_->lookupTransform("base", "laser", tf2::TimePointZero).transform.translation.x == 4;
    });
}

TEST_F(BufferTest, StaticOnlyRemapsDynamicTfToOneHiddenTopic)
{
  environment_.set("SHARED_TF_BUFFER_STATIC_ONLY", "true");
  buffer_ = SharedTfBuffer::get();
  const auto name = listener_name();
  EXPECT_EQ(helper_->count_subscribers(ns_ + "/tf"), 0u);
  const auto subscriptions =
    helper_->get_node_graph_interface()->get_subscriber_names_and_types_by_node(name, "/");
  EXPECT_EQ(subscriptions.count("/_" + name + "/unused_tf"), 1u);
  EXPECT_EQ(subscriptions.count(ns_ + "/tf_static"), 1u);
  auto fixed = publisher(true);
  wait([&]() {return fixed->get_subscription_count() == 1;});
  publish(fixed, transform("base", "laser", 2));
  available("base", "laser");
  auto dynamic = publisher();
  publish(dynamic, transform("map", "base", 1));
  EXPECT_FALSE(buffer_->canTransform("map", "base", tf2::TimePointZero));
  publish(fixed, transform("base", "laser", 5));
  wait([&]() {
      return buffer_->lookupTransform("base", "laser", tf2::TimePointZero).transform.translation.x == 5;
    });
}

TEST_F(BufferTest, BlockingLookupDoesNotBlockTheListener)
{
  buffer_ = SharedTfBuffer::get();
  auto dynamic = publisher();
  wait([&]() {return dynamic->get_subscription_count() == 1;});
  auto result = std::async(std::launch::async, [&]() {
      return buffer_->lookupTransform("map", "base", tf2::TimePointZero, tf2::durationFromSec(2));
    });
  publish(dynamic, transform("map", "base", 3));
  ASSERT_EQ(result.wait_for(3s), std::future_status::ready);
  EXPECT_DOUBLE_EQ(result.get().transform.translation.x, 3);
}

TEST_F(BufferTest, AsyncWaitUsesTheInternalTimerInterface)
{
  buffer_ = SharedTfBuffer::get();
  std::promise<void> called;
  auto notified = called.get_future();
  auto result = buffer_->waitForTransform("map", "base", tf2::TimePoint(std::chrono::seconds(100)),
    tf2::durationFromSec(2), [&](auto) {called.set_value();});
  auto dynamic = publisher();
  wait([&]() {return dynamic->get_subscription_count() == 1;});
  publish(dynamic, transform("map", "base", 4));
  ASSERT_EQ(notified.wait_for(3s), std::future_status::ready);
  EXPECT_DOUBLE_EQ(result.get().transform.translation.x, 4);
}

TEST_F(BufferTest, AsyncWaitTimesOut)
{
  buffer_ = SharedTfBuffer::get();
  std::promise<void> called;
  auto notified = called.get_future();
  auto result = buffer_->waitForTransform("map", "missing", tf2::TimePointZero,
    tf2::durationFromSec(0.05), [&](auto) {called.set_value();});
  ASSERT_EQ(notified.wait_for(3s), std::future_status::ready);
  EXPECT_THROW(result.get(), tf2::TransformException);
}

TEST_F(BufferTest, SimulationClockDrivesAsyncTimeouts)
{
  environment_.set("SHARED_TF_BUFFER_USE_SIM_TIME", "true");
  buffer_ = SharedTfBuffer::get();
  auto clock = helper_->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
  wait([&]() {return clock->get_subscription_count() == 1;});
  std::promise<void> called;
  auto notified = called.get_future();
  auto result = buffer_->waitForTransform("map", "missing", tf2::TimePointZero,
    tf2::durationFromSec(1), [&](auto) {called.set_value();});
  EXPECT_EQ(notified.wait_for(100ms), std::future_status::timeout);
  rosgraph_msgs::msg::Clock message;
  message.clock.sec = 100;
  clock->publish(message);
  ASSERT_EQ(notified.wait_for(3s), std::future_status::ready);
  EXPECT_THROW(result.get(), tf2::TransformException);
}
}  // namespace shared_tf_buffer_test
