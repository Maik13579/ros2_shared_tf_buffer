// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include "fixture.hpp"
#include <geometry_msgs/msg/point_stamped.hpp>
#include <tf2_ros/message_filter.hpp>

namespace shared_tf_buffer_test
{
using Point = geometry_msgs::msg::PointStamped;
using Filter = tf2_ros::MessageFilter<Point>;

TEST_F(BufferTest, MessageFilterQueuesUntilTheCppListenerReceivesTf)
{
  buffer_ = SharedTfBuffer::get();
  std::promise<Point::ConstSharedPtr> delivered;
  auto result = delivered.get_future();
  Filter filter(*buffer_, "map", 10, helper_, 2s);
  filter.registerCallback([&](const Point::ConstSharedPtr & point) {delivered.set_value(point);});
  auto point = std::make_shared<Point>();
  point->header.frame_id = "base";
  point->header.stamp.sec = 100;
  point->point.x = 2;
  filter.add(point);
  EXPECT_EQ(result.wait_for(20ms), std::future_status::timeout);
  auto fixed = publisher(true);
  publish(fixed, transform("map", "base", 3));
  ASSERT_EQ(result.wait_for(3s), std::future_status::ready);
  EXPECT_EQ(result.get(), point);
  EXPECT_DOUBLE_EQ(buffer_->lookupTransform("map", "base", tf2::TimePointZero).
    transform.translation.x, 3);
}

TEST_F(BufferTest, MessageFilterUsesTheSharedTimerForTimeouts)
{
  buffer_ = SharedTfBuffer::get();
  std::atomic<bool> delivered{false};
  Filter filter(*buffer_, "map", 10, helper_, 50ms);
  filter.registerCallback([&](const Point::ConstSharedPtr &) {delivered = true;});
  auto point = std::make_shared<Point>();
  point->header.frame_id = "base";
  point->header.stamp.sec = 100;
  std::weak_ptr<Point> queued = point;
  filter.add(point);
  point.reset();
  wait([&]() {return queued.expired();});
  EXPECT_TRUE(buffer_->setTransform(transform("map", "base", 1), "test", true));
  EXPECT_FALSE(delivered.load());
}

TEST_F(BufferTest, DestroyingMessageFilterCancelsQueuedRequests)
{
  buffer_ = SharedTfBuffer::get();
  std::atomic<bool> delivered{false};
  {
    Filter filter(*buffer_, "map", 10, helper_, 2s);
    filter.registerCallback([&](const Point::ConstSharedPtr &) {delivered = true;});
    auto point = std::make_shared<Point>();
    point->header.frame_id = "base";
    point->header.stamp.sec = 100;
    filter.add(point);
  }
  EXPECT_TRUE(buffer_->setTransform(transform("map", "base", 1), "test", true));
  EXPECT_FALSE(delivered.load());
}
}  // namespace shared_tf_buffer_test
