# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
import ctypes
import gc
import os
import threading
import weakref

import pytest
import rclpy
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
import tf2_py

from shared_tf_buffer_py import SharedTfBuffer
from utilities import transform, wait


def test_available_transform_resolves_immediately():
    buffer = SharedTfBuffer.get()
    buffer.set_transform_static(transform(), 'test')
    future = buffer.wait_for_transform_async('base', 'laser', Time())
    assert isinstance(future, Future)
    assert future.done()
    assert future.result() == buffer.lookup_transform('base', 'laser')


def test_wait_completes_from_the_cpp_listener_without_spinning_python(node):
    buffer = SharedTfBuffer.get()
    future = buffer.wait_for_transform_async('base', 'laser', Time(seconds=100))
    assert not future.done()
    called = threading.Event()
    future.add_done_callback(lambda _: called.set())
    qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publisher = node.create_publisher(TFMessage, 'tf_static', qos)
    publisher.publish(TFMessage(transforms=[transform()]))
    assert called.wait(5)
    assert future.result().transform.translation.x == 2.0


def test_pending_wait_observes_an_independent_cpp_writer():
    buffer = SharedTfBuffer.get()
    future = buffer.wait_for_transform_async('cpp_map', 'cpp_base', Time())
    library = ctypes.CDLL(os.environ['SHARED_TF_CPP_CONSUMER'])
    assert library.insert_from_cpp() == 1
    wait(future.done)
    assert future.result().transform.translation.x == 7.0


def test_full_wait_requires_both_transform_legs():
    buffer = SharedTfBuffer.get()
    future = buffer.wait_for_transform_full_async('map', Time(), 'laser', Time(), 'base')
    buffer.set_transform_static(transform('map', 'base', 3.0), 'test')
    assert not future.done()
    buffer.set_transform_static(transform(), 'test')
    wait(future.done)
    assert future.result().transform.translation.x == 5.0


@pytest.mark.parametrize('full', [False, True])
def test_async_lookups_resume_inside_an_rclpy_executor(node, full):
    buffer = SharedTfBuffer.get()
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    async def lookup():
        if full:
            return await buffer.lookup_transform_full_async(
                'base', Time(), 'laser', Time(), 'base')
        return await buffer.lookup_transform_async('base', 'laser', Time())

    task = executor.create_task(lookup)
    try:
        executor.spin_once(timeout_sec=0.1)
        assert not task.done()
        buffer.set_transform_static(transform(), 'test')
        executor.spin_until_future_complete(task, timeout_sec=5)
        assert task.done()
        assert task.result().transform.translation.x == 2.0
    finally:
        executor.shutdown()


def test_cancellation_stays_cancelled_after_transform_arrives():
    buffer = SharedTfBuffer.get()
    future = buffer.wait_for_transform_async('base', 'laser')
    future.cancel()
    buffer.set_transform_static(transform(), 'test')
    assert future.cancelled()
    assert future.result() is None
    later = buffer.wait_for_transform_async('base', 'laser')
    assert later.done()


def test_dropping_pending_future_releases_last_native_owner(node, settings):
    buffer = SharedTfBuffer.get()
    future = buffer.wait_for_transform_async('base', 'laser')
    wait(lambda: node.count_subscribers(settings + '/tf') == 1)
    del buffer
    gc.collect()
    assert node.count_subscribers(settings + '/tf') == 1
    reference = weakref.ref(future)
    del future
    gc.collect()
    assert reference() is None
    wait(lambda: node.count_subscribers(settings + '/tf') == 0)
    assert rclpy.ok()


def test_cancelled_full_wait_releases_both_requests_and_last_owner(node, settings):
    buffer = SharedTfBuffer.get()
    future = buffer.wait_for_transform_full_async('map', Time(), 'laser', Time(), 'base')
    wait(lambda: node.count_subscribers(settings + '/tf') == 1)
    del buffer
    gc.collect()
    future.cancel()
    wait(lambda: node.count_subscribers(settings + '/tf') == 0)
    assert future.cancelled()


@pytest.mark.parametrize('full', [False, True])
def test_cancelling_a_lookup_task_releases_its_native_wait(node, settings, full):
    buffer = SharedTfBuffer.get()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    if full:
        coroutine = buffer.lookup_transform_full_async('map', Time(), 'laser', Time(), 'base')
    else:
        coroutine = buffer.lookup_transform_async('map', 'laser')
    task = executor.create_task(coroutine)
    try:
        executor.spin_once(timeout_sec=0.1)
        wait(lambda: node.count_subscribers(settings + '/tf') == 1)
        del buffer
        task.cancel()
        gc.collect()
        wait(lambda: node.count_subscribers(settings + '/tf') == 0)
        assert task.cancelled()
    finally:
        executor.shutdown()


def test_old_transform_request_returns_a_standard_exception():
    buffer = SharedTfBuffer.get()
    buffer.set_transform(transform('map', 'base'), 'test')
    future = buffer.wait_for_transform_async('map', 'base', Time(seconds=1))
    wait(future.done)
    with pytest.raises(tf2_py.ExtrapolationException):
        future.result()


def test_many_waits_can_complete_cancel_and_reenter_the_buffer():
    buffer = SharedTfBuffer.get()
    futures = [buffer.wait_for_transform_async('base', 'laser') for _ in range(50)]
    for future in futures[::2]:
        future.cancel()
    observed = []
    futures[-1].add_done_callback(
        lambda _: observed.append(buffer.wait_for_transform_async('base', 'laser').result()))
    buffer.set_transform_static(transform(), 'test')
    wait(lambda: all(f.done() or f.cancelled() for f in futures))
    wait(lambda: len(observed) == 1)
    assert observed[0].transform.translation.x == 2.0
    assert all(f.cancelled() for f in futures[::2])
