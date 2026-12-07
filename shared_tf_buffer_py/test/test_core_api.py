# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
import pytest
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer as OfficialBuffer
import tf2_py

from shared_tf_buffer_py import SharedTfBuffer
from utilities import transform


def test_public_buffer_methods_are_exposed():
    buffer = SharedTfBuffer.get()
    public = [name for name in dir(OfficialBuffer) if not name.startswith('_') and
              callable(getattr(OfficialBuffer, name))]
    assert all(callable(getattr(buffer, name, None)) for name in public)


def test_frame_inspection_and_core_lookups_match_the_official_buffer(node):
    shared = SharedTfBuffer.get()
    official = OfficialBuffer(cache_time=Duration(seconds=10))
    for buffer in (shared, official):
        buffer.set_transform_static(transform('map', 'base', 3.0), 'test')
        buffer.set_transform_static(transform(), 'test')
    assert shared.all_frames_as_string() == official.all_frames_as_string()
    assert shared.all_frames_as_yaml() == official.all_frames_as_yaml()
    assert shared._getFrameStrings() == official._getFrameStrings()
    assert shared._frameExists('laser') and not shared._frameExists('missing')
    assert shared._allFramesAsDot(Time()) == official._allFramesAsDot(Time())
    args = ('map', Time(), 'laser', Time(), 'base')
    assert shared._chain(*args) == official._chain(*args)
    assert shared.lookup_transform_full_core(*args) == official.lookup_transform_full_core(*args)
    assert shared.can_transform_full_core(*args) == official.can_transform_full_core(*args)
    assert shared.can_transform_core('map', 'laser', Time()) == (True, '')
    assert shared.lookup_transform_core('map', 'laser', Time()) == \
        official.lookup_transform_core('map', 'laser', Time())
    assert shared.get_latest_common_time('map', 'laser') == \
        official.get_latest_common_time('map', 'laser')
    with pytest.raises(tf2_py.LookupException):
        shared.get_latest_common_time('map', 'missing')
    shared.time_jump_callback(None)
    official.clear()
    assert shared.can_transform_core('map', 'laser')[0] == \
        official.can_transform_core('map', 'laser', Time())[0]


def test_velocity_lookups_match_the_official_binding(node):
    shared = SharedTfBuffer.get()
    official = OfficialBuffer(cache_time=Duration(seconds=10))
    for buffer in (shared, official):
        for seconds in range(100, 105):
            value = transform('map', 'base', float(seconds))
            value.header.stamp.sec = seconds
            buffer.set_transform(value, 'test')
    args = ('base', 'map', Time(seconds=102), Duration(seconds=1))
    result = shared.lookupVelocityCore(*args)
    assert result == official.lookupVelocityCore(*args)
    assert isinstance(result, tuple) and len(result) == 2
    assert result[0][0] == pytest.approx(1.0)
    full = ('base', 'map', 'map', (0.0, 0.0, 0.0), 'base', *args[2:])
    assert shared.lookupVelocityFullCore(*full) == official.lookupVelocityFullCore(*full)
