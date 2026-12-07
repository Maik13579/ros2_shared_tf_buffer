// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#ifndef SHARED_TF_BUFFER_TEST__FIXTURE_HPP_
#define SHARED_TF_BUFFER_TEST__FIXTURE_HPP_
#include "environment.hpp"
#include "shared_tf_buffer/shared_tf_buffer.hpp"

#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <future>
#include <stdexcept>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/qos.hpp>

namespace shared_tf_buffer_test
{
using namespace std::chrono_literals;
using shared_tf_buffer::SharedTfBuffer;

class BufferTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    const char * arguments[] = {"test_shared_tf_buffer", "--ros-args", "-r",
      "__node:=global_remap", "-r", "/tf:=/global_tf", "-p", "use_sim_time:=true"};
    rclcpp::init(8, arguments);
  }
  static void TearDownTestSuite() {rclcpp::shutdown();}
  void SetUp() override
  {
    static std::atomic<unsigned> sequence{0};
    ns_ = "/shared_tf_buffer_test_" + std::to_string(++sequence);
    environment_.set("SHARED_TF_BUFFER_TF_TOPIC", ns_ + "/tf");
    environment_.set("SHARED_TF_BUFFER_TF_STATIC_TOPIC", ns_ + "/tf_static");
    rclcpp::NodeOptions options;
    options.use_global_arguments(false);
    helper_ = std::make_shared<rclcpp::Node>("helper", ns_, options);
  }
  void TearDown() override
  {
    buffer_.reset();
    wait([&]() {return helper_->count_subscribers(ns_ + "/tf_static") == 0;});
    helper_.reset();
  }
  template<typename Predicate>
  void wait(Predicate predicate, std::chrono::milliseconds timeout = 5s)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (!predicate()) {
      if (std::chrono::steady_clock::now() >= deadline) {
        throw std::runtime_error("Condition timed out");
      }
      std::this_thread::sleep_for(5ms);
    }
  }
  auto publisher(bool is_static = false)
  {
    rclcpp::QoS qos = tf2_ros::DynamicBroadcasterQoS();
    if (is_static) {qos = tf2_ros::StaticBroadcasterQoS();}
    return helper_->create_publisher<tf2_msgs::msg::TFMessage>(
      is_static ? "tf_static" : "tf", qos);
  }
  geometry_msgs::msg::TransformStamped transform(
    const std::string & parent, const std::string & child, double x, int seconds = 100)
  {
    geometry_msgs::msg::TransformStamped result;
    result.header.frame_id = parent;
    result.child_frame_id = child;
    result.header.stamp.sec = seconds;
    result.transform.translation.x = x;
    result.transform.rotation.w = 1.0;
    return result;
  }
  void publish(
    const rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr & publisher,
    const geometry_msgs::msg::TransformStamped & transform)
  {
    tf2_msgs::msg::TFMessage message;
    message.transforms.push_back(transform);
    publisher->publish(message);
  }
  void available(const std::string & target, const std::string & source)
  {
    wait([&]() {return buffer_->canTransform(target, source, tf2::TimePointZero);});
  }
  std::string listener_name()
  {
    std::string name;
    wait([&]() {
        const auto info = helper_->get_subscriptions_info_by_topic(ns_ + "/tf_static");
        if (info.size() != 1) {return false;}
        name = info.front().node_name();
        return true;
      });
    return name;
  }
  Environment environment_;
  std::string ns_;
  rclcpp::Node::SharedPtr helper_;
  std::shared_ptr<tf2_ros::Buffer> buffer_;
};
}  // namespace shared_tf_buffer_test
#endif
