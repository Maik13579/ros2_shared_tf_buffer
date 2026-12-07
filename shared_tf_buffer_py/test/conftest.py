# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
import gc
import uuid
import weakref

import pytest
import rclpy
from shared_tf_buffer_py import SharedTfBuffer, _async


@pytest.fixture(autouse=True)
def settings(monkeypatch):
    gc.collect()
    buffers = weakref.WeakSet()
    acquire = SharedTfBuffer.get

    def tracked_get():
        buffer = acquire()
        buffers.add(buffer)
        return buffer

    monkeypatch.setattr(SharedTfBuffer, 'get', staticmethod(tracked_get))
    for suffix in ('CACHE_TIME_SECONDS', 'STATIC_ONLY', 'USE_SIM_TIME', 'TF_TOPIC', 'TF_STATIC_TOPIC'):
        monkeypatch.delenv('SHARED_TF_BUFFER_' + suffix, raising=False)
    namespace = '/shared_tf_python_' + uuid.uuid4().hex
    monkeypatch.setenv('SHARED_TF_BUFFER_TF_TOPIC', namespace + '/tf')
    monkeypatch.setenv('SHARED_TF_BUFFER_TF_STATIC_TOPIC', namespace + '/tf_static')
    yield namespace
    _async._shutdown()
    # Failed assertions retain wrappers through tracebacks; release their native owners.
    for buffer in buffers:
        buffer._buffer = None
    gc.collect()


@pytest.fixture
def node(settings):
    rclpy.init()
    helper = rclpy.create_node('python_observer', namespace=settings)
    yield helper
    helper.destroy_node()
    rclpy.shutdown()
