# Copyright 2026 Maik Knof
# SPDX-License-Identifier: Apache-2.0
"""Per-subscription rates from an optional ros2_pulse preload."""

from contextlib import contextmanager
import json
import os
from pathlib import Path
import tempfile


@contextmanager
def child_environment(values):
    original = {key: os.environ.get(key) for key in values}
    os.environ.update(values)
    try:
        yield
    finally:
        for key, value in original.items():
            if value is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = value


class Pulse:
    def __init__(self, library, directory, topic):
        self.library = library
        self.directory = directory
        self.topic = topic
        self.temporary = None

    def __enter__(self):
        if self.library:
            self.temporary = tempfile.TemporaryDirectory(prefix='.pulse_', dir=self.directory)
        return self

    def __exit__(self, *args):
        if self.temporary:
            self.temporary.cleanup()

    def environment(self, role):
        if not self.library:
            return {}
        preload = str(self.library)
        if os.environ.get('LD_PRELOAD'):
            preload += ':' + os.environ['LD_PRELOAD']
        return {'LD_PRELOAD': preload,
                'ROS_TOPIC_STATS_OUTPUT_FILE': str(Path(self.temporary.name) / f'{role}.jsonl'),
                'ROS_TOPIC_STATS_FORMAT': 'jsonl', 'ROS_TOPIC_STATISTICS_PUBLISH_PERIOD': '0.25',
                'ROS_TOPIC_STATS_MAX_BYTES': '0', 'ROS_TOPIC_STATS_QUIET': '1',
                'ROS_TOPIC_STATS_JITTER': '0', 'ROS_PULSE_EMIT_IDLE': '1'}

    def measure(self, role, phase, side):
        path = Path(self.temporary.name) / f'{role}.jsonl'
        if not path.exists():
            raise RuntimeError(f'ros2_pulse produced no {role} log')
        selected = []
        for line in path.read_text().splitlines():
            window = json.loads(line)
            end = int(window['ts_ns'])
            start = end - round(window['window_s'] * 1e9)
            # window_s is rounded to milliseconds; keep a guard around both phase boundaries.
            if (window.get('partial', False) or start < phase['started_unix_ns'] + 2000000 or
                    end > phase['finished_unix_ns'] - 2000000):
                continue
            endpoints = [entry for entry in window.get('endpoints', [])
                         if entry['topic'] == self.topic and entry['side'] == side]
            if endpoints:
                selected.append({'ts_ns': window['ts_ns'], 'window_s': window['window_s'],
                                 'endpoints': endpoints})
        if not selected:
            raise RuntimeError(f'No complete ros2_pulse {side} windows inside the measurement; '
                               'use --duration 1 or longer and check tracing support')
        duration = sum(window['window_s'] for window in selected)
        endpoints = {}
        for window in selected:
            for entry in window['endpoints']:
                accumulated = endpoints.setdefault(entry['id'], {
                    'id': entry['id'], 'node': entry.get('node'), 'estimated_messages': 0.0})
                accumulated['estimated_messages'] += window['window_s'] * (
                    entry.get('inter_hz', 0) + entry.get('intra_hz', 0))
        rates = [{**entry, 'hz': entry['estimated_messages'] / duration}
                 for entry in endpoints.values()]
        aggregate = sum(entry['hz'] for entry in rates)
        return {'window_seconds': duration, 'window_count': len(selected),
                'aggregate_hz': aggregate, 'mean_endpoint_hz': aggregate / len(rates),
                'min_endpoint_hz': min(entry['hz'] for entry in rates),
                'max_endpoint_hz': max(entry['hz'] for entry in rates),
                'endpoints': rates, 'windows': selected}
