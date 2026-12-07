// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include "fixture.hpp"

namespace shared_tf_buffer_test
{
TEST_F(BufferTest, LastReferenceDestroysNodeAndNextAcquisitionCreatesFreshInstance)
{
  buffer_ = SharedTfBuffer::get();
  const auto name = listener_name();
  std::weak_ptr<tf2_ros::Buffer> weak = buffer_;
  auto remaining = buffer_;
  buffer_.reset();
  EXPECT_FALSE(weak.expired());
  remaining.reset();
  EXPECT_TRUE(weak.expired());
  wait([&]() {return helper_->count_subscribers(ns_ + "/tf_static") == 0;});
  EXPECT_TRUE(rclcpp::ok());
  buffer_ = SharedTfBuffer::get();
  EXPECT_NE(name, listener_name());
  EXPECT_FALSE(buffer_->canTransform("map", "base", tf2::TimePointZero));
}

TEST_F(BufferTest, FinalReferenceCanBeReleasedInsideATfCallback)
{
  auto last = SharedTfBuffer::get();
  std::weak_ptr<tf2_ros::Buffer> weak = last;
  std::promise<void> called;
  auto notified = called.get_future();
  auto result = last->waitForTransform("map", "base", tf2::TimePoint(std::chrono::seconds(100)),
    tf2::durationFromSec(2), [&](auto) {
      last.reset();
      called.set_value();
    });
  auto dynamic = publisher();
  wait([&]() {return dynamic->get_subscription_count() == 1;});
  publish(dynamic, transform("map", "base", 6));
  ASSERT_EQ(notified.wait_for(3s), std::future_status::ready);
  EXPECT_DOUBLE_EQ(result.get().transform.translation.x, 6);
  EXPECT_TRUE(weak.expired());
  wait([&]() {return helper_->count_subscribers(ns_ + "/tf_static") == 0;});
  EXPECT_TRUE(rclcpp::ok());
  buffer_ = SharedTfBuffer::get();
}

TEST_F(BufferTest, RepeatedImmediateCreationAndReleaseStopsEveryWorker)
{
  for (int i = 0; i < 10; ++i) {
    std::weak_ptr<tf2_ros::Buffer> weak;
    {
      auto current = SharedTfBuffer::get();
      weak = current;
    }
    EXPECT_TRUE(weak.expired());
  }
}
}  // namespace shared_tf_buffer_test
