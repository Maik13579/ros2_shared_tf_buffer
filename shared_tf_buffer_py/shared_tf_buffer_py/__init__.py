# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
"""Python access to the process's shared C++ TF2 buffer and listener."""

from tf2_ros import BufferInterface

from . import _native
from . import _async


class Buffer(BufferInterface):
    """TF2 Python interface backed by the process's shared C++ buffer.

    Times accept rclpy objects, ROS time messages, or seconds. ``None`` and
    zero select the latest transform. Timeouts use the same duration formats;
    omission checks immediately. Lookup failures raise standard tf2_py
    exceptions. Mutations affect every consumer of this shared buffer.
    """

    def __init__(self):
        """Acquire the C++ buffer using the current registry environment settings."""
        super().__init__()
        self._buffer = _native.get()

    def lookup_transform(self, target_frame, source_frame, time=None, timeout=None):
        """Return source-to-target TransformStamped at time, waiting up to timeout."""
        return self._buffer.lookup_transform(target_frame, source_frame, time, timeout)

    def lookup_transform_full(
        self, target_frame, target_time, source_frame, source_time, fixed_frame, timeout=None
    ):
        """Return a transform between source/target times through fixed_frame."""
        return self._buffer.lookup_transform_full(
            target_frame, target_time, source_frame, source_time, fixed_frame, timeout
        )

    def wait_for_transform_async(self, target_frame, source_frame, time=None):
        """Return a cancellable rclpy Future containing the requested transform.

        The future keeps the native buffer alive until completion, cancellation,
        or collection. TF notifications complete it when the requested time is
        available; lookup errors are stored on the future. Pending completions
        without an attached rclpy executor run on the Python completion thread.
        """
        if self.can_transform_core(target_frame, source_frame, time)[0]:
            future = _async.TransformFuture()
            future.set_result(self.lookup_transform_core(target_frame, source_frame, time))
            return future
        return _async.submit(self._buffer, (target_frame, source_frame, time))

    async def lookup_transform_async(self, target_frame, source_frame, time=None):
        """Await the transform in an rclpy executor and return TransformStamped."""
        future = self.wait_for_transform_async(target_frame, source_frame, time)
        try:
            return await future
        finally:
            if not future.done():
                future.cancel()

    def wait_for_transform_full_async(
        self, target_frame, target_time, source_frame, source_time, fixed_frame
    ):
        """Return a cancellable future waiting for both paths through fixed_frame."""
        args = (target_frame, target_time, source_frame, source_time, fixed_frame)
        if self.can_transform_full_core(*args)[0]:
            future = _async.TransformFuture()
            future.set_result(self.lookup_transform_full_core(*args))
            return future
        return _async.submit(self._buffer, args, full=True)

    async def lookup_transform_full_async(
        self, target_frame, target_time, source_frame, source_time, fixed_frame
    ):
        """Await a TransformStamped between separate source and target times."""
        future = self.wait_for_transform_full_async(
            target_frame, target_time, source_frame, source_time, fixed_frame)
        try:
            return await future
        finally:
            if not future.done():
                future.cancel()

    def can_transform(
        self, target_frame, source_frame, time=None, timeout=None, return_debug_tuple=False
    ):
        """Return availability, or (available, error) when return_debug_tuple is true."""
        result = self._buffer.can_transform(target_frame, source_frame, time, timeout)
        return result if return_debug_tuple else result[0]

    def can_transform_full(
        self, target_frame, target_time, source_frame, source_time, fixed_frame,
        timeout=None, return_debug_tuple=False
    ):
        """Check availability at separate source/target times through fixed_frame."""
        result = self._buffer.can_transform_full(
            target_frame, target_time, source_frame, source_time, fixed_frame, timeout
        )
        return result if return_debug_tuple else result[0]

    def set_transform(self, transform, authority):
        """Insert a dynamic TransformStamped for all consumers; return acceptance."""
        return self._buffer.set_transform(transform, authority, False)

    def set_transform_static(self, transform, authority):
        """Insert a static TransformStamped for all consumers; return acceptance."""
        return self._buffer.set_transform(transform, authority, True)

    def clear(self):
        """Clear cached dynamic history for every consumer of this buffer."""
        self._buffer.clear()

    def time_jump_callback(self, time_jump):
        """Clear dynamic history with the official Python callback signature.

        Jump details are unused because clearing is unconditional. The C++
        buffer owns clock-jump registration; this method provides compatibility
        for callers invoking the Python hook directly.
        """
        self.clear()

    def all_frames_as_yaml(self):
        """Return the frame graph and buffer diagnostics as YAML text."""
        return self._buffer.all_frames_as_yaml()

    def all_frames_as_string(self):
        """Return TF2's human-readable frame summary."""
        return self._buffer.all_frames_as_string()

    def get_latest_common_time(self, target_frame, source_frame):
        """Return the frames' latest common timestamp as rclpy.time.Time."""
        return self._buffer.get_latest_common_time(target_frame, source_frame)

    def can_transform_core(self, target_frame, source_frame, time=None):
        """Immediately return (available, error) using the TF2 core interface."""
        return self._buffer.can_transform_core(target_frame, source_frame, time)

    def can_transform_full_core(
        self, target_frame, target_time, source_frame, source_time, fixed_frame
    ):
        """Immediately return (available, error) for the full TF2 query."""
        return self._buffer.can_transform_full_core(
            target_frame, target_time, source_frame, source_time, fixed_frame)

    def lookup_transform_core(self, target_frame, source_frame, time=None):
        """Return a TransformStamped immediately, raising a tf2_py error on failure."""
        return self._buffer.lookup_transform(target_frame, source_frame, time, None)

    def lookup_transform_full_core(
        self, target_frame, target_time, source_frame, source_time, fixed_frame
    ):
        """Return the full source/target-time TransformStamped immediately."""
        return self._buffer.lookup_transform_full(
            target_frame, target_time, source_frame, source_time, fixed_frame, None)

    def lookupVelocityCore(self, tracking_frame, observation_frame, time, averaging_interval):
        """Return ((vx, vy, vz), (wx, wy, wz)) over the averaging interval."""
        return self._buffer.lookupVelocityCore(
            tracking_frame, observation_frame, time, averaging_interval)

    def lookupVelocityFullCore(
        self, tracking_frame, observation_frame, reference_frame, reference_point,
        reference_point_frame, time, averaging_interval
    ):
        """Return velocity tuples in reference_frame at the specified reference point."""
        return self._buffer.lookupVelocityFullCore(
            tracking_frame, observation_frame, reference_frame, reference_point,
            reference_point_frame, time, averaging_interval)

    def _frameExists(self, frame_id):
        """Return whether TF2 knows frame_id."""
        return self._buffer._frameExists(frame_id)

    def _getFrameStrings(self):
        """Return known frame IDs as a list of strings."""
        return self._buffer._getFrameStrings()

    def _allFramesAsDot(self, time=None):
        """Return the frame graph in Graphviz DOT format at the supplied time."""
        return self._buffer._allFramesAsDot(time)

    def _chain(self, target_frame, target_time, source_frame, source_time, fixed_frame):
        """Return the frame chain for a full source/target-time query."""
        return self._buffer._chain(target_frame, target_time, source_frame, source_time, fixed_frame)


class SharedTfBuffer:
    """Factory matching the C++ SharedTfBuffer.get() entry point."""

    @staticmethod
    def get():
        """Return a Buffer wrapper sharing the process's C++ TF runtime."""
        return Buffer()


__all__ = ['Buffer', 'SharedTfBuffer']
