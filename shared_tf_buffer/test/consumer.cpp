// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include "shared_tf_buffer/shared_tf_buffer.hpp"

std::shared_ptr<tf2_ros::Buffer> SHARED_TF_CONSUMER()
{
  return shared_tf_buffer::SharedTfBuffer::get();
}
