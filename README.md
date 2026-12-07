# ROS 2 Shared TF Buffer

Share one C++ TF2 buffer and listener between ROS 2 nodes in the same process.
Consumers receive shared pointers; the last reference releases the helper node,
listener, and executor. Supports Humble, Jazzy, and Lyrical.

| Package | Purpose |
| --- | --- |
| [shared_tf_buffer](shared_tf_buffer/README.md) | C++ library, registry, and environment configuration |
| [shared_tf_buffer_py](shared_tf_buffer_py/README.md) | Optional Python bindings to the same C++ buffer |
| [shared_tf_buffer_test](shared_tf_buffer_test/README.md) | Optional local CPU and latency benchmarks |

Works inside component containers. The buffer, node, and executor stay in C++
when accessed from Python. Configuration comes from environment variables, with
an explicit static-only mode and standard TF2 QoS defaults.

See [benchmarks](BENCHMARK.md) for comparisons with the official Python listener.

Apache License 2.0. See [LICENSE](LICENSE). Maintainer: Maik Knof.
