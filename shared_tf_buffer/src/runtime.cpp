// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include "runtime.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <exception>
#include <random>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/srv/frame_graph.hpp>
#include <tf2_ros/create_timer_ros.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace shared_tf_buffer::detail
{
namespace
{
std::string unique_name()
{
  std::random_device random;
  std::array<unsigned char, 16> bytes{};
  for (auto & byte : bytes) {byte = static_cast<unsigned char>(random());}
  bytes[6] = static_cast<unsigned char>((bytes[6] & 0x0f) | 0x40);
  bytes[8] = static_cast<unsigned char>((bytes[8] & 0x3f) | 0x80);
  std::string name = "shared_tf_buffer_";
  constexpr char digits[] = "0123456789abcdef";
  for (const auto byte : bytes) {
    name += digits[byte >> 4];
    name += digits[byte & 0x0f];
  }
  return name;
}

// Prefer the newer node-interface constructor when the installed TF2 provides it.
template<typename TimerT, typename = void>
struct TimerFactory
{
  static std::shared_ptr<TimerT> make(const rclcpp::Node::SharedPtr & node)
  {
    return std::make_shared<TimerT>(
      node->get_node_base_interface(), node->get_node_timers_interface());
  }
};

template<typename TimerT>
struct TimerFactory<TimerT, std::void_t<typename TimerT::RequiredInterfaces>>
{
  static std::shared_ptr<TimerT> make(const rclcpp::Node::SharedPtr & node)
  {
    return std::make_shared<TimerT>(typename TimerT::RequiredInterfaces(
        node->get_node_base_interface(), node->get_node_timers_interface()));
  }
};
}  // namespace

struct Runtime
{
  Runtime(const Configuration & configuration, rclcpp::Context::SharedPtr context)
  {
    const auto name = unique_name();
    const auto dynamic_topic = configuration.static_only ?
      "/_" + name + "/unused_tf" : configuration.tf_topic;
    rclcpp::NodeOptions options;
    options.context(context).use_global_arguments(false).use_clock_thread(false);
    options.start_parameter_services(false).start_parameter_event_publisher(false);
    options.append_parameter_override("use_sim_time", configuration.use_sim_time);
    options.arguments({"--ros-args", "-r", "/tf:=" + dynamic_topic,
        "-r", "/tf_static:=" + configuration.tf_static_topic});
    node = std::make_shared<rclcpp::Node>(name, options);
    rclcpp::ExecutorOptions executor_options;
    executor_options.context = std::move(context);
    executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>(executor_options);
    buffer = std::make_unique<tf2_ros::Buffer>(node->get_clock(), configuration.cache_time);
    // Own the diagnostic service here so it is available across TF2 constructor versions.
    frames_service = node->create_service<tf2_msgs::srv::FrameGraph>("~/tf2_frames",
      [buffer = buffer.get()](
        const tf2_msgs::srv::FrameGraph::Request::SharedPtr,
        tf2_msgs::srv::FrameGraph::Response::SharedPtr response) {
        response->frame_yaml = buffer->allFramesAsYAML();
      });
    buffer->setCreateTimerInterface(TimerFactory<tf2_ros::CreateTimerROS>::make(node));
    listener = std::make_unique<tf2_ros::TransformListener>(*buffer, node, false);
    executor->add_node(node);
    buffer->setUsingDedicatedThread(true);
    RCLCPP_INFO(node->get_logger(),
      "Shared TF buffer: cache=%.9g s, static_only=%s, use_sim_time=%s, tf=%s, tf_static=%s",
      tf2::durationToSec(configuration.cache_time), configuration.static_only ? "true" : "false",
      configuration.use_sim_time ? "true" : "false", dynamic_topic.c_str(),
      configuration.tf_static_topic.c_str());
  }

  // Reverse destruction order keeps the node and executor alive through buffer cleanup.
  rclcpp::Node::SharedPtr node;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
  std::unique_ptr<tf2_ros::Buffer> buffer;
  rclcpp::Service<tf2_msgs::srv::FrameGraph>::SharedPtr frames_service;
  std::unique_ptr<tf2_ros::TransformListener> listener;
  std::exception_ptr failure;
  std::atomic<bool> finished{false};
};

Owner::Owner(const Configuration & configuration, rclcpp::Context::SharedPtr context)
: runtime_(std::make_shared<Runtime>(configuration, std::move(context)))
{
  worker_ = std::thread([runtime = runtime_]() {
      try {
        runtime->executor->spin();
      } catch (const std::exception & error) {
        runtime->failure = std::current_exception();
        RCLCPP_ERROR(runtime->node->get_logger(), "TF executor stopped: %s", error.what());
      } catch (...) {
        runtime->failure = std::current_exception();
        RCLCPP_ERROR(runtime->node->get_logger(), "TF executor stopped with an unknown exception");
      }
      runtime->finished.store(true);
    });
  // cancel() before spin() starts can be lost when spin() sets its running flag.
  while (!runtime_->executor->is_spinning() && !runtime_->finished.load()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  if (runtime_->finished.load()) {
    worker_.join();
    if (runtime_->failure) {std::rethrow_exception(runtime_->failure);}
    throw std::runtime_error("ROS context stopped while starting the shared TF executor");
  }
}

Owner::~Owner()
{
  runtime_->executor->cancel();
  if (worker_.get_id() == std::this_thread::get_id()) {
    // The worker retains Runtime until spin() returns, so the active callback can
    // safely finish even when it releases the last public buffer pointer.
    worker_.detach();
  } else {
    worker_.join();
  }
}

tf2_ros::Buffer * Owner::buffer() const
{
  if (!runtime_->node->get_node_base_interface()->get_context()->is_valid()) {
    throw std::runtime_error("The shared TF buffer's ROS context has been shut down");
  }
  if (runtime_->finished.load() && runtime_->failure) {
    std::rethrow_exception(runtime_->failure);
  }
  return runtime_->buffer.get();
}
}  // namespace shared_tf_buffer::detail
