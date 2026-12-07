# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
"""Python access to the process's shared C++ TF2 buffer and listener."""

from tf2_ros import BufferInterface

from . import _native


class Buffer(BufferInterface):
    """TF2 Python transform interface backed by the shared C++ buffer."""

    def __init__(self):
        super().__init__()
        self._buffer = _native.get()

    def lookup_transform(self, target_frame, source_frame, time=None, timeout=None):
        return self._buffer.lookup_transform(target_frame, source_frame, time, timeout)

    def lookup_transform_full(
        self, target_frame, target_time, source_frame, source_time, fixed_frame, timeout=None
    ):
        return self._buffer.lookup_transform_full(
            target_frame, target_time, source_frame, source_time, fixed_frame, timeout
        )

    def can_transform(
        self, target_frame, source_frame, time=None, timeout=None, return_debug_tuple=False
    ):
        result = self._buffer.can_transform(target_frame, source_frame, time, timeout)
        return result if return_debug_tuple else result[0]

    def can_transform_full(
        self, target_frame, target_time, source_frame, source_time, fixed_frame,
        timeout=None, return_debug_tuple=False
    ):
        result = self._buffer.can_transform_full(
            target_frame, target_time, source_frame, source_time, fixed_frame, timeout
        )
        return result if return_debug_tuple else result[0]

    def set_transform(self, transform, authority):
        return self._buffer.set_transform(transform, authority, False)

    def set_transform_static(self, transform, authority):
        return self._buffer.set_transform(transform, authority, True)

    def clear(self):
        self._buffer.clear()

    def all_frames_as_yaml(self):
        return self._buffer.all_frames_as_yaml()


class SharedTfBuffer:
    """Factory matching the C++ SharedTfBuffer.get() entry point."""

    @staticmethod
    def get():
        return Buffer()


__all__ = ['Buffer', 'SharedTfBuffer']
