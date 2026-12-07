# Benchmarks

At 1,000 TF messages/s with 32 transforms/message, one shared C++ listener used **10.2%
CPU**, compared with **73.5%** for the official Python listener. That is **86% lower
receive CPU** in this workload.

With eight consumers at the same input rate, the shared listener received **1000
messages/s**. The independent Python listeners averaged **237 messages/s each** and
returned transforms with a p95 age of **104.2 ms**. Single-consumer observed-update
latency stayed around 1–2 ms for both implementations.

Measured on 2026-12-07 with a 12th Gen Intel Core i5-12500H, Linux 6.8, ROS 2 Jazzy,
Python 3.12.3, Fast DDS (`rmw_fastrtps_cpp`), and Release builds. TF2: `0.36.20`;
rclcpp: `28.1.18`; rclpy: `7.1.11`; shared buffer: `0.1.0`. CPU affinity covered all 16
logical CPUs, with an unlimited container CPU quota.

## Measurement method

A separate C++ process publishes reliable, volatile TF messages with depth 100. Every
message updates 1 or 32 children of `map`. Each listener keeps ten seconds of history.
Python queries the last child using the latest available transform.

Each case creates fresh publisher and consumer processes, waits for TF availability, and
warms up for one second. A three-second listen-only window measures receiving CPU. A
second three-second window adds Python lookups targeting 1,000 calls/s in total. Setup,
discovery, warm-up, summarization, and teardown are outside the consumer CPU windows.
RSS is sampled after the lookup window, after roughly seven seconds of cache history.

Consumer CPU includes every thread in that process, including DDS and the listener
executor; 100% equals one fully occupied core. Publisher CPU is recorded separately in
the JSON. Publisher counters bracket each window and include the short control exchange
and summarization interval.

The official implementation uses one `tf2_ros.Buffer` and `TransformListener` per
consumer, each attached to a helper node. All Python nodes share one executor thread.
Shared consumers hold Python wrappers for one C++ buffer, listener, helper node, and
executor thread. Single-consumer rows compare listener execution. Eight-consumer rows
combine C++ reception with sharing.

One query has a randomized offset in each one-millisecond polling slot, using seed 42.
Missed slots are skipped; measured lookup rates are shown below. Multiple consumers
receive queries in turn, sharing the total polling budget. Lookup duration includes
returning a Python `TransformStamped`. Observed-update latency runs from the publisher
timestamp to the first lookup seeing that sequence for that consumer. Latest-transform
age includes every lookup. Intermediate sequences can be skipped by sampling; these
latency distributions describe observed updates. Subscription rates are measured
separately with ros2_pulse.

Each scenario has three repetitions, with backend order alternating. Table cells are
medians of the three per-run measurements, including each per-run p95. The raw JSON
contains counts and mean/median/p95/min/max timings.

## One consumer: CPU without the probe

[Per-run measurements](shared_tf_buffer_test/benchmarks/2026-12-07-single.json).

| TF messages/s | TF/message | Python listen CPU | C++ listen CPU | Python CPU with lookups | C++ CPU with lookups |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 10 | 1 | 0.94% | 0.28% | 8.47% | 8.01% |
| 10 | 32 | 1.54% | 0.31% | 9.84% | 8.41% |
| 100 | 1 | 8.25% | 2.23% | 14.98% | 8.70% |
| 100 | 32 | 14.20% | 2.84% | 20.85% | 10.23% |
| 1,000 | 1 | 33.00% | 8.81% | 38.32% | 14.27% |
| 1,000 | 32 | 73.49% | 10.24% | 80.29% | 17.22% |

## One consumer: lookup cost and visibility

| TF messages/s | TF/message | Python lookup median / p95 | C++ lookup median / p95 | Python update p95 | C++ update p95 |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 10 | 1 | 45.3 / 168.3 µs | 42.5 / 177.8 µs | 2.037 ms | 2.031 ms |
| 10 | 32 | 47.0 / 176.5 µs | 42.7 / 187.3 µs | 2.241 ms | 2.158 ms |
| 100 | 1 | 49.5 / 157.3 µs | 38.6 / 128.6 µs | 1.977 ms | 1.879 ms |
| 100 | 32 | 51.6 / 161.3 µs | 43.3 / 174.3 µs | 2.202 ms | 1.998 ms |
| 1,000 | 1 | 46.5 / 95.6 µs | 39.3 / 117.1 µs | 1.173 ms | 1.126 ms |
| 1,000 | 32 | 42.0 / 100.1 µs | 41.0 / 125.7 µs | 1.208 ms | 1.174 ms |

Single-consumer lookup durations were similar; the official binding had lower p95 lookup
duration in several cases. The receive-CPU reduction is the clearest gain in this
matrix. Polling, scheduler wakeups, message construction, and skipped observations
contribute to the visibility measurements.

| TF messages/s | TF/message | Publisher Hz, Python / C++ | Lookup Hz, Python / C++ | RSS MiB, Python / C++ |
| ---: | ---: | ---: | ---: | ---: |
| 10 | 1 | 10.0 / 10.0 | 837.3 / 849.5 | 68.9 / 67.4 |
| 10 | 32 | 10.0 / 10.0 | 850.6 / 850.8 | 69.3 / 67.9 |
| 100 | 1 | 100.0 / 100.0 | 840.4 / 861.7 | 68.9 / 67.4 |
| 100 | 32 | 100.0 / 100.0 | 802.2 / 852.7 | 71.6 / 69.9 |
| 1,000 | 1 | 999.6 / 1000.1 | 858.2 / 874.0 | 69.7 / 68.3 |
| 1,000 | 32 | 999.9 / 999.9 | 718.5 / 871.7 | 92.9 / 91.4 |

## Subscription rates and sharing with ros2_pulse

[Per-run measurements and probe
windows](shared_tf_buffer_test/benchmarks/2026-12-07-pulse.json). These cases use 32
transforms/message and ros2_pulse `0.7.0` in both publisher and consumer. Their CPU
figures include probe overhead.

[ros2_pulse
counts](https://github.com/TanayK07/ros2_pulse/tree/v0.7.0#per-node-per-endpoint-breakdown)
successful middleware takes for Python and callback starts for C++. It samples every 250
ms. Only complete probe windows wholly inside each measurement phase are averaged,
weighted by duration. Supporting endpoint records are stored in the JSON. Rates count TF
messages; each message contains 32 transforms.

Eight Python consumers have eight TF subscriptions, while eight shared consumers use one
subscription. Per-subscription rates show whether each listener keeps up; aggregate
rates show the total duplicate receive work.

| Input Hz | Consumers | Python Hz/sub, listen / lookup | C++ Hz/sub, listen / lookup | Python aggregate Hz, listen | C++ aggregate Hz, listen |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 100 | 1 | 100.0 / 100.0 | 100.0 / 100.0 | 100.0 | 100.0 |
| 100 | 8 | 100.0 / 100.0 | 100.0 / 100.0 | 800.0 | 100.0 |
| 1,000 | 1 | 1000.0 / 1000.0 | 1000.0 / 1000.0 | 1000.0 | 1000.0 |
| 1,000 | 8 | 236.8 / 236.1 | 999.9 / 1000.0 | 1894.5 | 999.9 |

### Eight-consumer resources and visibility

| Input Hz | Listener | Listen CPU | CPU with lookups | Lookups/s | Update p95 | Latest age p95 | RSS MiB |
| ---: | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 100 | Python × 8 | 48.93% | 53.66% | 496.6 | 10.149 ms | 10.148 ms | 92.9 |
| 100 | Shared C++ | 2.33% | 9.30% | 843.3 | 9.373 ms | 9.861 ms | 70.3 |
| 1,000 | Python × 8 | 106.39% | 106.67% | 82.7 | 104.157 ms | 104.157 ms | 119.4 |
| 1,000 | Shared C++ | 11.05% | 16.93% | 866.1 | 1.176 ms | 1.176 ms | 91.8 |

At 100 Hz, every subscription keeps up, and sharing cuts duplicate listener work. At
1,000 Hz, the Python executor saturates: receive rate and application lookup rate fall,
and the cached transforms become older. The shared C++ listener keeps receiving at the
publication rate and leaves more CPU available for Python lookups.

## Run locally

```bash
source /opt/ros/${ROS_DISTRO}/setup.bash
source /root/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=183
export ROS_LOG_DIR=/root/ros2_ws/log/shared_tf_buffer_benchmark

ros2 run shared_tf_buffer_test benchmark_tf_buffer \
  --rates 10 100 1000 --transforms-per-message 1 32 --buffers 1 \
  --repetitions 3 --duration 3 --warmup 1 --lookup-hz 1000 \
  --output single.json

ros2 run shared_tf_buffer_test benchmark_tf_buffer --pulse \
  --rates 100 1000 --transforms-per-message 32 --buffers 1 8 \
  --repetitions 3 --duration 3 --warmup 1 --lookup-hz 1000 \
  --output pulse.json
```

See the [benchmark package](shared_tf_buffer_test/README.md) for the available controls.
