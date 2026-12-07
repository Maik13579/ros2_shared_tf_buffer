# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
import ctypes
import gc
import os
import threading
import time
import uuid
import weakref

import pytest
import rclpy
import tf2_geometry_msgs  # noqa: F401; registers geometry message transforms
import tf2_py
from builtin_interfaces.msg import Time as TimeMessage
from geometry_msgs.msg import PointStamped, TransformStamped
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_msgs.msg import TFMessage

from shared_tf_buffer_py import SharedTfBuffer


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


def test_shares_with_an_independent_cpp_consumer():
    first = SharedTfBuffer.get()
    second = SharedTfBuffer.get()
    library = ctypes.CDLL(os.environ['SHARED_TF_CPP_CONSUMER'])
    assert library.insert_from_cpp() == 1
    assert first.lookup_transform('cpp_map', 'cpp_base').transform.translation.x == 7.0
    assert second.lookup_transform('cpp_map', 'cpp_base').transform.translation.x == 7.0
    del first
    assert second.can_transform('cpp_map', 'cpp_base')


@pytest.mark.parametrize('stamp', [None, 0.0, 2.0, Time(), Time(seconds=2), TimeMessage(sec=2)])
def test_returns_ros_messages_and_accepts_python_times(stamp):
    buffer = SharedTfBuffer.get()
    assert buffer.set_transform_static(transform(), 'test')
    result = buffer.lookup_transform('base', 'laser', stamp, Duration(seconds=0.1))
    assert isinstance(result, TransformStamped)
    assert result.header.frame_id == 'base'
    assert result.child_frame_id == 'laser'
    assert result.transform.translation.x == 2.0
    assert buffer.can_transform('base', 'laser', stamp)
    assert 'laser' in buffer.all_frames_as_yaml()


def test_full_lookups_and_python_transform_interface():
    buffer = SharedTfBuffer.get()
    buffer.set_transform_static(transform(), 'test')
    assert buffer.can_transform_full('base', Time(), 'laser', Time(), 'base')
    result = buffer.lookup_transform_full('base', Time(), 'laser', Time(), 'base')
    assert result.transform.translation.x == 2.0
    point = PointStamped()
    point.header.frame_id = 'laser'
    point.point.x = 1.0
    assert buffer.transform(point, 'base').point.x == 3.0
    assert buffer.transform_full(point, 'base', Time(), 'base').point.x == 3.0


def test_errors_are_standard_tf2_exceptions():
    buffer = SharedTfBuffer.get()
    with pytest.raises(tf2_py.LookupException):
        buffer.lookup_transform('missing_target', 'missing_source')
    available, error = buffer.can_transform('missing_target', 'missing_source', return_debug_tuple=True)
    assert not available
    assert error
    for invalid in (-1.0, float('nan'), float('inf'), 1e100):
        with pytest.raises(ValueError):
            buffer.can_transform('base', 'laser', timeout=invalid)


def test_blocking_lookup_releases_the_gil(node):
    buffer = SharedTfBuffer.get()
    publisher = node.create_publisher(TFMessage, 'tf', 100)
    wait(lambda: publisher.get_subscription_count() == 1)
    message = TFMessage(transforms=[transform('map', 'base', 4.0)])
    stop = threading.Event()

    def publish():
        # Discovery can precede data delivery readiness; keep publishing during the lookup.
        while not stop.wait(0.05):
            message.transforms[0].header.stamp = node.get_clock().now().to_msg()
            publisher.publish(message)

    worker = threading.Thread(target=publish)
    worker.start()
    try:
        result = buffer.lookup_transform('map', 'base', timeout=Duration(seconds=2))
        assert result.transform.translation.x == 4.0
    finally:
        stop.set()
        worker.join()


def test_static_only_and_last_reference_cleanup(node, settings, monkeypatch):
    monkeypatch.setenv('SHARED_TF_BUFFER_STATIC_ONLY', 'true')
    buffer = SharedTfBuffer.get()
    remaining = SharedTfBuffer.get()
    qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    fixed = node.create_publisher(TFMessage, 'tf_static', qos)
    wait(lambda: fixed.get_subscription_count() == 1)
    assert node.count_subscribers(settings + '/tf') == 0
    fixed.publish(TFMessage(transforms=[transform()]))
    wait(lambda: buffer.can_transform('base', 'laser'))
    del buffer
    gc.collect()
    assert remaining.can_transform('base', 'laser')
    del remaining
    gc.collect()
    wait(lambda: fixed.get_subscription_count() == 0)
    assert rclpy.ok()


def test_configuration_is_frozen_until_recreation(monkeypatch):
    buffer = SharedTfBuffer.get()
    monkeypatch.setenv('SHARED_TF_BUFFER_CACHE_TIME_SECONDS', 'invalid')
    another = SharedTfBuffer.get()
    del another, buffer
    gc.collect()
    with pytest.raises(ValueError, match='SHARED_TF_BUFFER_CACHE_TIME_SECONDS'):
        SharedTfBuffer.get()
