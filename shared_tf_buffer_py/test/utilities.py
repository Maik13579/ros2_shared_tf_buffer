# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
import time
from geometry_msgs.msg import TransformStamped


def wait(predicate, timeout=5.0):
    deadline = time.monotonic() + timeout
    while not predicate():
        if time.monotonic() >= deadline:
            raise AssertionError('Condition timed out')
        time.sleep(0.005)


def transform(parent='base', child='laser', x=2.0):
    message = TransformStamped()
    message.header.frame_id = parent
    message.child_frame_id = child
    message.header.stamp.sec = 100
    message.transform.translation.x = x
    message.transform.rotation.w = 1.0
    return message
