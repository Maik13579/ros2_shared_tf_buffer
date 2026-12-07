# shared_tf_buffer_test

Local benchmarks comparing `shared_tf_buffer_py` with the official
`tf2_ros.Buffer` and `tf2_ros.TransformListener`.

## Run

```bash
RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
ros2 run shared_tf_buffer_test benchmark_tf_buffer \
  --rates 10 100 1000 --transforms-per-message 1 32 --buffers 1 \
  --duration 3 --warmup 1 --lookup-hz 1000 --repetitions 3 \
  --output tf_buffer_benchmark.json
```

`--duration` applies to each of two measurement windows: listening without
queries, then listening while Python queries the latest transform. `--buffers`
selects the number of consumers in one process. Official consumers each have a
buffer and listener; shared consumers access one C++ buffer and listener. Both
use one executor thread per process. Lists of rates, message sizes, and consumer
counts form a scenario matrix. Each case uses fresh publisher and consumer
processes and unique TF topics. Backend order alternates between repetitions.

The publisher sends dynamic TF messages from a separate C++ process. Each message
updates all frames, with `map` as their parent. Queries target the last frame;
multiple consumers receive queries in turn at the configured total lookup rate.
Each polling slot has a randomized query offset to avoid synchronization with
periodic TF traffic. Missed slots are skipped and the actual lookup rate is recorded.
The cache is ten seconds, with standard TF QoS: reliable, volatile, depth 100.

## Measurements

- Consumer CPU covers every thread in the Python process, including its C++ or
  Python executor. Setup, discovery, warm-up, and result summarization are outside
  the CPU window. 100% CPU equals one fully occupied core.
- Publisher rate and CPU come from counters sampled around each window. They
  include the short control exchange and result summarization interval.
- Update latency runs from the publisher's ROS timestamp to the first Python
  lookup that observes that sequence for a consumer. It includes the lookup
  polling interval and message construction. The publisher and consumer share
  the host's system clock.
- Latest-transform age includes every query, including repeated queries of an
  unchanged transform. Lookup duration measures the API call returning a Python
  `TransformStamped`.
- Observed updates count changes seen by queries across consumers. Intermediate
  updates can be skipped by polling. This count describes application
  observations; it cannot measure listener delivery losses.
- RSS is the consumer process's current resident memory after each window.

JSON output contains environment details and each run's counts, CPU, RSS, rate,
and mean/median/p95/min/max timings. Invalid transforms, missing subscriptions,
missing updates, and child-process failures terminate the run with an error.

## Subscription rates with ros2_pulse

Add `--pulse` to preload [ros2_pulse](https://github.com/TanayK07/ros2_pulse) into
the publisher and consumer processes. JSON output includes per-subscription
receive rates, aggregate rates, publisher rates, and the supporting probe windows
for each measurement phase. The probe samples every 250 ms; complete windows
inside the CPU measurement window contribute to the rate summary.

For Python, ros2_pulse counts successful middleware takes; for C++ it counts
subscription callback starts. Rates are TF messages per second, with all
transforms in a message counted together. Multiple official listeners each have
an endpoint; shared consumers have one endpoint. Compare the rate per endpoint
alongside the aggregate rate and subscription count. CPU measurements from a
`--pulse` run include the probe's threads and file output.

See [benchmark results](../BENCHMARK.md) for measurements and interpretation.

## C++ publisher component

`shared_tf_buffer_test::Publisher` is also available as a ROS component. Its
parameters are `benchmark.rate_hz`, `benchmark.transforms_per_message`, and
`benchmark.topic`. The standalone `benchmark_tf_publisher` executable provides
the control pipe used by the benchmark runner.
