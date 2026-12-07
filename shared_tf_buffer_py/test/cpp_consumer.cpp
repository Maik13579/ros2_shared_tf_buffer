// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
#include "shared_tf_buffer/shared_tf_buffer.hpp"

extern "C" int insert_from_cpp()
{
  try {
    auto buffer = shared_tf_buffer::SharedTfBuffer::get();
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = "cpp_map";
    transform.child_frame_id = "cpp_base";
    transform.transform.translation.x = 7.0;
    transform.transform.rotation.w = 1.0;
    return buffer->setTransform(transform, "cpp_consumer", true) ? 1 : 0;
  } catch (...) {
    return 0;
  }
}
