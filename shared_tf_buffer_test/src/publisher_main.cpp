// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include "shared_tf_buffer_test/publisher.hpp"

#include <chrono>
#include <ctime>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<shared_tf_buffer_test::Publisher>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread worker([&executor]() {executor.spin();});
  while (!executor.is_spinning()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  std::cout << "{\"ready\":true}" << std::endl;
  std::string command;
  while (std::getline(std::cin, command) && command != "stop") {
    if (command == "sample") {
      const auto now = std::chrono::steady_clock::now().time_since_epoch();
      timespec cpu{};
      clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &cpu);
      std::cout << "{\"monotonic_ns\":" <<
        std::chrono::duration_cast<std::chrono::nanoseconds>(now).count() <<
        ",\"cpu_ns\":" << (cpu.tv_sec * 1000000000LL + cpu.tv_nsec) <<
        ",\"published\":" << node->published() <<
        ",\"subscriptions\":" << node->subscribers() << "}" << std::endl;
    }
  }
  executor.cancel();
  worker.join();
  rclcpp::shutdown();
  return 0;
}
