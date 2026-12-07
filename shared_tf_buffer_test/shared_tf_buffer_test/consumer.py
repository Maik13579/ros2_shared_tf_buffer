# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
"""One fresh consumer process per benchmark phase."""

import gc
import math
import os
from pathlib import Path
import random
import statistics
import threading
import time
import traceback


def distribution(samples):
    """Summarize samples using linearly interpolated percentiles."""
    ordered = sorted(samples)
    if not ordered:
        return {'count': 0, 'mean': None, 'median': None, 'p95': None, 'min': None, 'max': None}
    index = (len(ordered) - 1) * 0.95
    lower = math.floor(index)
    upper = math.ceil(index)
    p95 = ordered[lower] + (ordered[upper] - ordered[lower]) * (index - lower)
    return {'count': len(ordered), 'mean': statistics.mean(ordered),
            'median': statistics.median(ordered), 'p95': p95,
            'min': ordered[0], 'max': ordered[-1]}


class Consumer:
    def __init__(self, backend, count, namespace, transforms):
        from rclpy.duration import Duration
        from rclpy.time import Time

        self.zero = Time()
        self.child = f'frame_{transforms - 1}'
        self.child_index = transforms - 1
        self.nodes = []
        self.listeners = []
        self.buffers = []
        self.executor = None
        self.thread = None
        self.stop = threading.Event()
        self.thread_error = None
        self.backend = backend
        if backend == 'shared':
            for key, value in {
                'CACHE_TIME_SECONDS': '10', 'STATIC_ONLY': 'false', 'USE_SIM_TIME': 'false',
                'TF_TOPIC': namespace + '/tf', 'TF_STATIC_TOPIC': namespace + '/tf_static',
            }.items():
                os.environ['SHARED_TF_BUFFER_' + key] = value
            from shared_tf_buffer_py import SharedTfBuffer
            self.buffers = [SharedTfBuffer.get() for _ in range(count)]
        else:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from tf2_ros import Buffer, TransformListener

            rclpy.init(args=[])
            self.executor = SingleThreadedExecutor()
            for index in range(count):
                node = rclpy.create_node(f'python_listener_{index}', namespace=namespace,
                                        start_parameter_services=False, cli_args=[
                                            '--ros-args', '-r', '/tf:=' + namespace + '/tf',
                                            '-r', '/tf_static:=' + namespace + '/tf_static',
                                            '-r', 'tf2_frames:=~/tf2_frames'])
                buffer = Buffer(cache_time=Duration(seconds=10), node=node)
                self.nodes.append(node)
                self.buffers.append(buffer)
                self.listeners.append(TransformListener(buffer, node, spin_thread=False))
                self.executor.add_node(node)
            self.thread = threading.Thread(target=self.spin)
            self.thread.start()

    def spin(self):
        try:
            while not self.stop.is_set():
                self.executor.spin_once(timeout_sec=0.05)
        except BaseException:
            self.thread_error = traceback.format_exc()

    def check_executor(self):
        if self.thread_error:
            raise RuntimeError(self.thread_error)

    def lookup(self, index):
        return self.buffers[index].lookup_transform('map', self.child, self.zero)

    def warmup(self, seconds):
        deadline = time.monotonic() + 15.0
        for buffer in self.buffers:
            while not buffer.can_transform('map', self.child, self.zero):
                self.check_executor()
                if time.monotonic() >= deadline:
                    raise TimeoutError('No TF received during discovery')
                time.sleep(0.01)
        time.sleep(seconds)
        self.check_executor()

    def measure(self, seconds, lookup_hz):
        self.check_executor()
        # Seed outside the measurement window so an old initial transform is excluded.
        previous = [int(self.lookup(i).transform.translation.x) for i in range(len(self.buffers))]
        lookup_us = []
        latency_ms = []
        age_ms = []
        first_sequences = list(previous)
        randomizer = random.Random(42)
        cpu_start = time.process_time_ns()
        started_unix_ns = time.time_ns()
        start = time.monotonic_ns()
        end = start + int(seconds * 1e9)
        if lookup_hz == 0:
            time.sleep(seconds)
        else:
            period = round(1e9 / lookup_hz)
            slot = 0
            scheduled = start + randomizer.randrange(period)
            calls = 0
            while time.monotonic_ns() < end:
                now = time.monotonic_ns()
                if scheduled > now:
                    time.sleep((scheduled - now) / 1e9)
                if time.monotonic_ns() >= end:
                    break
                index = calls % len(self.buffers)
                before = time.perf_counter_ns()
                transform = self.lookup(index)
                after = time.perf_counter_ns()
                observed = time.time_ns()
                lookup_us.append((after - before) / 1000)
                stamp = transform.header.stamp.sec * 1000000000 + transform.header.stamp.nanosec
                age = (observed - stamp) / 1e6
                sequence = int(transform.transform.translation.x)
                if (age < 0 or transform.header.frame_id != 'map' or
                        transform.child_frame_id != self.child or
                        transform.transform.translation.y != self.child_index or
                        sequence < previous[index]):
                    raise RuntimeError('Invalid transform or clock moved backwards')
                age_ms.append(age)
                if sequence != previous[index]:
                    latency_ms.append(age)
                    previous[index] = sequence
                calls += 1
                # One randomized query per slot avoids phase-locking to periodic TF traffic.
                # Skip missed slots instead of issuing a burst of catch-up lookups.
                slot = max(slot + 1, (time.monotonic_ns() - start) // period + 1)
                scheduled = start + slot * period + randomizer.randrange(period)
        stop = time.monotonic_ns()
        finished_unix_ns = time.time_ns()
        cpu_stop = time.process_time_ns()
        self.check_executor()
        rss_kib = next(int(line.split()[1]) for line in
                       Path('/proc/self/status').read_text().splitlines() if line.startswith('VmRSS:'))
        wall = (stop - start) / 1e9
        return {'wall_seconds': wall, 'cpu_seconds': (cpu_stop - cpu_start) / 1e9,
                'started_unix_ns': started_unix_ns, 'finished_unix_ns': finished_unix_ns,
                'cpu_percent': 100 * (cpu_stop - cpu_start) / (stop - start),
                'rss_mib': rss_kib / 1024, 'lookup_hz': len(lookup_us) / wall,
                'lookup_us': distribution(lookup_us), 'update_latency_ms': distribution(latency_ms),
                'latest_transform_age_ms': distribution(age_ms),
                'sequence_advance': [b - a for a, b in zip(first_sequences, previous)]}

    def close(self):
        if self.executor is not None:
            # Stop spinning before shutdown destroys the executor's guard conditions.
            self.stop.set()
            self.thread.join(timeout=5)
            if self.thread.is_alive():
                raise RuntimeError('Python executor did not stop')
            self.executor.shutdown()
            for listener in self.listeners:
                listener.unregister()
            self.listeners.clear()
            self.buffers.clear()
            gc.collect()
            for node in self.nodes:
                self.executor.remove_node(node)
                node.destroy_node()
            import rclpy
            rclpy.shutdown()
            self.check_executor()
        else:
            self.buffers.clear()
            gc.collect()


def worker(connection, backend, count, namespace, transforms):
    consumer = None
    try:
        consumer = Consumer(backend, count, namespace, transforms)
        connection.send({'ready': True, 'pid': os.getpid()})
        while True:
            command = connection.recv()
            if command['action'] == 'stop':
                break
            if command['action'] == 'warmup':
                consumer.warmup(command['seconds'])
                connection.send({'ready': True})
            else:
                connection.send(consumer.measure(command['seconds'], command['lookup_hz']))
    except BaseException:
        connection.send({'error': traceback.format_exc()})
    finally:
        if consumer is not None:
            consumer.close()
        connection.close()
