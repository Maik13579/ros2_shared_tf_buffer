// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#ifndef SHARED_TF_BUFFER__CONFIGURATION_HPP_
#define SHARED_TF_BUFFER__CONFIGURATION_HPP_

#include <string>
#include <tf2/time.hpp>

namespace shared_tf_buffer::detail
{
struct Configuration
{
  tf2::Duration cache_time;
  bool static_only;
  bool use_sim_time;
  std::string tf_topic;
  std::string tf_static_topic;
  static Configuration from_environment();
};
}  // namespace shared_tf_buffer::detail
#endif
