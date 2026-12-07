# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
"""Run isolated C++/Python TF listener comparisons and save per-run measurements."""

import argparse
from contextlib import contextmanager
from datetime import datetime, timezone
import itertools
import json
import math
import multiprocessing
import os
from pathlib import Path
import platform
import select
import subprocess
import sys
import uuid
from xml.etree import ElementTree

from ament_index_python.packages import get_package_prefix, get_package_share_directory

from .consumer import worker
from .pulse import child_environment, Pulse


def receive(connection, timeout=30):
    if not connection.poll(timeout):
        raise TimeoutError('Consumer did not respond')
    result = connection.recv()
    if 'error' in result:
        raise RuntimeError(result['error'])
    return result


@contextmanager
def consumer(backend, count, namespace, transforms, environment):
    context = multiprocessing.get_context('spawn')
    parent, child = context.Pipe()
    process = context.Process(target=worker, args=(child, backend, count, namespace, transforms))
    with child_environment(environment):
        process.start()
    child.close()
    try:
        receive(parent)
        yield parent
    finally:
        if process.is_alive():
            try:
                parent.send({'action': 'stop'})
            except (BrokenPipeError, OSError):
                pass
        process.join(5)
        if process.is_alive():
            process.terminate()
            process.join(5)
        if process.is_alive():
            process.kill()
            process.join()
        parent.close()
        if process.exitcode != 0:
            raise RuntimeError(f'Consumer exited with code {process.exitcode}')


class Publisher:
    def __init__(self, rate, transforms, namespace, environment):
        executable = Path(get_package_prefix('shared_tf_buffer_test')) / 'lib' / \
            'shared_tf_buffer_test' / 'benchmark_tf_publisher'
        self.process = subprocess.Popen([
            str(executable), '--ros-args', '-p', f'benchmark.rate_hz:={float(rate)}',
            '-p', f'benchmark.transforms_per_message:={transforms}',
            '-p', f'benchmark.topic:={namespace}/tf',
        ], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True,
           env={**os.environ, **environment})

    def read(self):
        if not select.select([self.process.stdout], [], [], 15)[0]:
            raise TimeoutError('Publisher did not respond')
        line = self.process.stdout.readline()
        if not line:
            raise RuntimeError(f'Publisher exited with code {self.process.poll()}')
        return json.loads(line)

    def sample(self):
        self.process.stdin.write('sample\n')
        self.process.stdin.flush()
        return self.read()

    def __enter__(self):
        try:
            self.read()
        except BaseException:
            self.__exit__(None, None, None)
            raise
        return self

    def __exit__(self, *args):
        if self.process.poll() is None:
            try:
                self.process.stdin.write('stop\n')
                self.process.stdin.flush()
                self.process.wait(timeout=5)
            except (BrokenPipeError, subprocess.TimeoutExpired):
                self.process.terminate()
                try:
                    self.process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait()
        self.process.stdin.close()
        self.process.stdout.close()
        if self.process.returncode != 0:
            raise RuntimeError(f'Publisher exited with code {self.process.returncode}')


def run_case(backend, rate, transforms, buffers, duration, warmup, lookup_hz,
             pulse_library=None, pulse_directory=None):
    namespace = '/tf_benchmark_' + uuid.uuid4().hex
    result = {'backend': backend, 'target_hz': rate, 'transforms_per_message': transforms,
              'buffers': buffers}
    with Pulse(pulse_library, pulse_directory, namespace + '/tf') as pulse:
        with consumer(backend, buffers, namespace, transforms,
                      pulse.environment('consumer')) as connection:
            with Publisher(rate, transforms, namespace, pulse.environment('publisher')) as publisher:
                connection.send({'action': 'warmup', 'seconds': warmup})
                receive(connection, 20 + warmup)
                for phase, frequency in (('listen', 0), ('lookup', lookup_hz)):
                    before = publisher.sample()
                    expected = 1 if backend == 'shared' else buffers
                    if before['subscriptions'] != expected:
                        raise RuntimeError(
                            f"Expected {expected} listeners, got {before['subscriptions']}")
                    connection.send({'action': 'measure', 'seconds': duration, 'lookup_hz': frequency})
                    measured = receive(connection, duration + 15)
                    after = publisher.sample()
                    wall_ns = after['monotonic_ns'] - before['monotonic_ns']
                    measured.update({
                        'publisher_hz': (after['published'] - before['published']) * 1e9 / wall_ns,
                        'publisher_cpu_percent': 100 * (after['cpu_ns'] - before['cpu_ns']) / wall_ns,
                        'subscriptions': before['subscriptions'],
                    })
                    if phase == 'lookup' and not measured['update_latency_ms']['count']:
                        raise RuntimeError('No TF updates observed during the lookup phase')
                    result[phase] = measured
        if pulse_library:
            for phase in ('listen', 'lookup'):
                result[phase]['pulse_receive'] = pulse.measure('consumer', result[phase], 'recv')
                result[phase]['pulse_publish'] = pulse.measure('publisher', result[phase], 'pub')
                expected = 1 if backend == 'shared' else buffers
                if len(result[phase]['pulse_receive']['endpoints']) != expected:
                    raise RuntimeError('ros2_pulse did not observe every TF subscription')
    return result


def environment(pulse=False):
    cpu = next((line.split(':', 1)[1].strip() for line in
                Path('/proc/cpuinfo').read_text().splitlines() if line.startswith('model name')), '')
    versions = {}
    packages = ['rclcpp', 'rclpy', 'tf2', 'tf2_ros', 'tf2_ros_py', 'shared_tf_buffer']
    if pulse:
        packages.append('ros2_pulse')
    for package in packages:
        manifest = Path(get_package_share_directory(package)) / 'package.xml'
        versions[package] = ElementTree.parse(manifest).findtext('version')
    quota = Path('/sys/fs/cgroup/cpu.max')
    return {'date_utc': datetime.now(timezone.utc).isoformat(), 'cpu': cpu,
            'affinity_cpus': sorted(os.sched_getaffinity(0)), 'platform': platform.platform(),
            'cpu_max': quota.read_text().strip() if quota.exists() else None,
            'load_average': list(os.getloadavg()),
            'python': platform.python_version(), 'ros_distro': os.environ.get('ROS_DISTRO'),
            'rmw': os.environ.get('RMW_IMPLEMENTATION', 'ROS default'), 'packages': versions,
            'cache_time_seconds': 10, 'qos': 'reliable, volatile, keep_last=100',
            'lookup_schedule': 'one uniform random offset per polling slot; seed=42; missed slots skipped',
            'latency_clock': 'CLOCK_REALTIME; publisher and consumer on the same host'}


def positive(value):
    result = float(value)
    if not math.isfinite(result) or result <= 0:
        raise argparse.ArgumentTypeError('must be finite and positive')
    return result


def positive_integer(value):
    result = int(value)
    if result < 1:
        raise argparse.ArgumentTypeError('must be positive')
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--rates', nargs='+', type=positive, default=[10, 100, 1000])
    parser.add_argument('--transforms-per-message', nargs='+', type=positive_integer, default=[1, 32])
    parser.add_argument('--buffers', nargs='+', type=positive_integer, default=[1])
    parser.add_argument('--repetitions', type=positive_integer, default=3)
    parser.add_argument('--duration', type=positive, default=3,
                        help='seconds in each of the listen-only and lookup phases')
    parser.add_argument('--warmup', type=positive, default=1)
    parser.add_argument('--lookup-hz', type=positive, default=1000,
                        help='total lookup attempts per second across all consumers')
    parser.add_argument('--output', type=Path, default=Path('tf_buffer_benchmark.json'))
    parser.add_argument('--pulse', action='store_true',
                        help='preload ros2_pulse to measure per-subscription receive rates')
    args = parser.parse_args(argv)
    if max(args.rates) > 1000000 or args.lookup_hz > 1000000:
        parser.error('rates must be at most 1000000 Hz')
    if max(args.transforms_per_message) > 10000:
        parser.error('at most 10000 transforms per message')
    if args.pulse and args.duration < 1:
        parser.error('--pulse needs --duration 1 or longer for complete probe windows')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    settings = vars(args).copy()
    settings['output'] = str(args.output)
    pulse_library = None
    if args.pulse:
        pulse_library = Path(get_package_prefix('ros2_pulse')) / 'lib' / 'libros2_pulse.so'
        if not pulse_library.is_file():
            parser.error(f'ros2_pulse library missing: {pulse_library}')
    data = {'environment': environment(args.pulse), 'settings': settings, 'runs': []}
    for repetition in range(args.repetitions):
        # Alternate order to distribute cache, temperature, and background-load effects.
        order = ('python', 'shared') if repetition % 2 == 0 else ('shared', 'python')
        for rate, transforms, buffers in itertools.product(
                args.rates, args.transforms_per_message, args.buffers):
            for backend in order:
                result = run_case(backend, rate, transforms, buffers,
                                  args.duration, args.warmup, args.lookup_hz,
                                  pulse_library, args.output.parent.resolve())
                result['repetition'] = repetition + 1
                data['runs'].append(result)
                args.output.write_text(json.dumps(data, indent=2, allow_nan=False) + '\n')
                receive_rate = ''
                if args.pulse:
                    receive_rate = (f", receive {result['listen']['pulse_receive']['mean_endpoint_hz']:.1f}"
                                    ' Hz/subscription')
                print(f"{backend:6} {rate:g} Hz x {transforms} TF, {buffers} consumers, "
                      f"run {repetition + 1}: listen CPU {result['listen']['cpu_percent']:.1f}%, "
                      f"lookup CPU {result['lookup']['cpu_percent']:.1f}%, "
                      f"update p95 {result['lookup']['update_latency_ms']['p95']:.3f} ms{receive_rate}",
                      flush=True)
    print(f'Measurements saved to {args.output}', flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
