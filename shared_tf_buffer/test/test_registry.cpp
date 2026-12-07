// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include "fixture.hpp"
#include <vector>
#include <tf2_msgs/srv/frame_graph.hpp>

std::shared_ptr<tf2_ros::Buffer> consumer_a();
std::shared_ptr<tf2_ros::Buffer> consumer_b();

namespace shared_tf_buffer_test
{
TEST_F(BufferTest, SharesBetweenLibrariesAndUsesTheDefaultContext)
{
  buffer_ = consumer_a();
  auto other = consumer_b();
  EXPECT_EQ(buffer_.get(), other.get());
  EXPECT_FALSE(buffer_.owner_before(other));
  EXPECT_FALSE(other.owner_before(buffer_));
  EXPECT_TRUE(buffer_->isUsingDedicatedThread());
  EXPECT_EQ(buffer_->getCacheLength(), std::chrono::seconds(10));
  EXPECT_TRUE(rclcpp::ok());
  const auto name = listener_name();
  EXPECT_EQ(name.find("shared_tf_buffer_"), 0u);
  wait([&]() {return helper_->count_subscribers(ns_ + "/tf") == 1u;});
  const auto service_name = "/" + name + "/tf2_frames";
  auto client = helper_->create_client<tf2_msgs::srv::FrameGraph>(service_name);
  ASSERT_TRUE(client->wait_for_service(5s)) << service_name;
  ASSERT_TRUE(buffer_->setTransform(transform("map", "base", 1), "test", true));
  auto response = client->async_send_request(std::make_shared<tf2_msgs::srv::FrameGraph::Request>());
  ASSERT_EQ(rclcpp::spin_until_future_complete(helper_, response, 5s),
    rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_EQ(response.get()->frame_yaml, buffer_->allFramesAsYAML());
}

TEST_F(BufferTest, ConcurrentFirstAcquisitionCreatesOneInstance)
{
  constexpr std::size_t count = 16;
  std::vector<std::shared_ptr<tf2_ros::Buffer>> buffers(count);
  std::vector<std::exception_ptr> errors(count);
  std::vector<std::thread> threads;
  std::promise<void> start;
  const auto ready = start.get_future().share();
  for (std::size_t i = 0; i < count; ++i) {
    threads.emplace_back([&, i]() {
        ready.wait();
        try {buffers[i] = SharedTfBuffer::get();} catch (...) {errors[i] = std::current_exception();}
      });
  }
  start.set_value();
  for (auto & thread : threads) {thread.join();}
  for (std::size_t i = 0; i < count; ++i) {
    ASSERT_FALSE(errors[i]);
    ASSERT_EQ(buffers.front().get(), buffers[i].get());
  }
  listener_name();
  EXPECT_EQ(helper_->count_subscribers(ns_ + "/tf_static"), 1u);
}

TEST_F(BufferTest, FreezesConfigurationUntilAllReferencesAreReleased)
{
  environment_.set("SHARED_TF_BUFFER_CACHE_TIME_SECONDS", "2.5");
  buffer_ = SharedTfBuffer::get();
  EXPECT_EQ(buffer_->getCacheLength(), std::chrono::milliseconds(2500));
  environment_.set("SHARED_TF_BUFFER_CACHE_TIME_SECONDS", "invalid");
  EXPECT_EQ(SharedTfBuffer::get().get(), buffer_.get());
  buffer_.reset();
  EXPECT_THROW(SharedTfBuffer::get(), std::invalid_argument);
  environment_.set("SHARED_TF_BUFFER_CACHE_TIME_SECONDS", "1");
  buffer_ = SharedTfBuffer::get();
  EXPECT_EQ(buffer_->getCacheLength(), std::chrono::seconds(1));
}

TEST_F(BufferTest, ConfiguredCachePrunesOldDynamicTransforms)
{
  environment_.set("SHARED_TF_BUFFER_CACHE_TIME_SECONDS", "1");
  buffer_ = SharedTfBuffer::get();
  ASSERT_TRUE(buffer_->setTransform(transform("map", "base", 1, 100), "test"));
  ASSERT_TRUE(buffer_->setTransform(transform("map", "base", 2, 102), "test"));
  ASSERT_TRUE(buffer_->setTransform(transform("map", "base", 3, 104), "test"));
  EXPECT_FALSE(buffer_->canTransform("map", "base", tf2::TimePoint(std::chrono::seconds(100))));
  EXPECT_DOUBLE_EQ(buffer_->lookupTransform("map", "base", tf2::TimePointZero).transform.translation.x, 3);
}
}  // namespace shared_tf_buffer_test
