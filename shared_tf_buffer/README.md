# shared_tf_buffer

Share one `tf2_ros::Buffer` and listener between consumers in the same process.

## Usage

```cpp
#include <shared_tf_buffer/shared_tf_buffer.hpp>

// Keep this pointer as a member for as long as your node needs TF.
auto buffer = shared_tf_buffer::SharedTfBuffer::get();
auto transform = buffer->lookupTransform(
  "map", "base_link", tf2::TimePointZero, tf2::durationFromSec(0.1));
```

Declare `<depend>shared_tf_buffer</depend>` in your package manifest and link
the shared library:

```cmake
find_package(shared_tf_buffer REQUIRED)
target_link_libraries(my_target PRIVATE shared_tf_buffer::shared_tf_buffer)
```

Consumers call the same factory and receive the same buffer. Transform queries
use the TF2 API and exceptions. The listener fills the buffer as messages arrive.

## Configuration

Set these environment variables before the first acquisition:

| Variable | Default | Meaning |
| --- | --- | --- |
| `SHARED_TF_BUFFER_CACHE_TIME_SECONDS` | `10.0` | Dynamic transform history duration |
| `SHARED_TF_BUFFER_STATIC_ONLY` | `false` | Receive TF traffic only from `/tf_static` |
| `SHARED_TF_BUFFER_USE_SIM_TIME` | `false` | Use `/clock` |
| `SHARED_TF_BUFFER_TF_TOPIC` | `/tf` | Absolute dynamic TF topic |
| `SHARED_TF_BUFFER_TF_STATIC_TOPIC` | `/tf_static` | Absolute static TF topic |

Booleans accept `true`, `false`, `1`, and `0`, ignoring case. Cache duration must
be positive, finite, and representable in nanoseconds. Invalid values raise an
exception. Settings stay fixed until all consumers release the buffer; the next
acquisition reads them again. Change the environment during application startup.

Static-only mode remaps `/tf` to `/_shared_tf_buffer_<uuid>/unused_tf`. One idle
dynamic subscription remains. `/tf_static` stays subscribed and receives later
updates. Both subscriptions use standard TF2 QoS defaults.

## Ownership and execution

The registry lives in one shared library, which every consumer must link to.
It holds a weak pointer; returned buffer pointers also keep the supporting C++
runtime alive. One UUID-named node runs on its own single-threaded executor in
the caller's process, including inside component containers. The node exposes
`~/tf2_frames` for its frame graph.

The default `rclcpp::Context` is reused and initialized if needed. Call
`rclcpp::init` first when your application needs ROS command-line options
and signal handling. Helper-node settings come from the environment, independent
of global ROS arguments. Final release destroys the helper resources and leaves
the context running. Release existing pointers after context shutdown before
acquiring a new instance.

Final release from a consumer thread joins the worker. Release inside a TF
callback keeps resources alive until that callback finishes. Keep callbacks short and release
message filters or cancel asynchronous waits when their consumers are destroyed.
The library configures the timer interface for `waitForTransform()` and owns the
dedicated-thread setting. `clear()` and inserted transforms affect all users.

Each instance shares one TF topic pair within the process and uses the default
C++ context.
