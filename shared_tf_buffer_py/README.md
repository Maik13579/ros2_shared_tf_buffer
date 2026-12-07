# shared_tf_buffer_py

Optional Python bindings to [shared_tf_buffer](../shared_tf_buffer/README.md).
The buffer, node, listener, executor, and registry are C++. Python wrappers share
the same native instance with C++ consumers in the process.

## Usage

```python
from rclpy.duration import Duration
from shared_tf_buffer_py import SharedTfBuffer

buffer = SharedTfBuffer.get()
transform = buffer.lookup_transform(
    'map', 'base_link', timeout=Duration(seconds=0.1))
available = buffer.can_transform('map', 'base_link')
```

Each factory call returns a Python wrapper holding the shared native buffer.
Keep the wrapper alive while using TF. The last consumer releases the C++ helper
resources. The factory uses the default C++ context and initializes it when needed.

Time and timeout arguments accept `rclpy` time/duration objects, ROS time/duration
messages, or numeric seconds. `None` and a zero timestamp select the latest
transform. An omitted timeout checks immediately. Results are
`geometry_msgs.msg.TransformStamped` messages. Lookup errors are standard
`tf2_py` exceptions, and blocking native calls release the GIL.

## Asynchronous TF filtering

The wait methods return `rclpy.task.Future` objects whose result is a
`TransformStamped`. The asynchronous lookup methods are coroutines for use in
an `rclpy` executor:

```python
from rclpy.time import Time

transform = await buffer.lookup_transform_async('map', 'base_link', Time())
```

This node holds incoming points until their transform is available, then
publishes them in `map`:

```python
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_point
from tf2_py import TransformException
from shared_tf_buffer_py import SharedTfBuffer


class FilteredPoints(Node):
    def __init__(self):
        super().__init__('filtered_points')
        self.buffer = SharedTfBuffer.get()
        self.pending = set()
        self.output = self.create_publisher(PointStamped, 'points_in_map', 10)
        self.input = self.create_subscription(PointStamped, 'points', self.on_point, 10)

    async def on_point(self, point):
        future = self.buffer.wait_for_transform_async(
            'map', point.header.frame_id, Time.from_msg(point.header.stamp))
        self.pending.add(future)
        try:
            transform = await future
            if not future.cancelled():
                self.output.publish(do_transform_point(point, transform))
        except TransformException as error:
            self.get_logger().warning(str(error))
        finally:
            self.pending.discard(future)

    def destroy_node(self):
        for future in tuple(self.pending):
            future.cancel()
        return super().destroy_node()
```

Pending futures keep the shared C++ buffer alive. Cancelling or discarding a
future releases its native requests. Native TF notifications wake one Python
completion thread. Awaited ROS callbacks resume through their `rclpy` executor;
done callbacks on pending futures without an attached executor run on the
completion thread. Already available transforms resolve immediately. Full
asynchronous lookups accept separate source and target times and
a fixed frame, matching `lookup_transform_full`.

## Transform messages

The wrapper inherits TF2's `BufferInterface`. Import the appropriate TF2 message
adapter before calling `transform` or `transform_full`:

```python
import tf2_geometry_msgs  # Registers geometry message transforms.
from geometry_msgs.msg import PointStamped

point = PointStamped()
point.header.frame_id = 'laser'
point.point.x = 1.0
point_in_base = buffer.transform(point, 'base_link')
```

## Interface

| Methods | Result | Behavior |
| --- | --- | --- |
| `SharedTfBuffer.get()` | `Buffer` | Acquire a wrapper for the shared C++ runtime. |
| `lookup_transform` | `TransformStamped` | Source-to-target transform at a timestamp, with an optional timeout. |
| `lookup_transform_full` | `TransformStamped` | Separate source and target times through a fixed frame. |
| `lookup_transform_async`, `lookup_transform_full_async` | Coroutine returning `TransformStamped` | Await availability in an `rclpy` executor. |
| `wait_for_transform_async`, `wait_for_transform_full_async` | `rclpy.task.Future` | Resolve with `TransformStamped`; `cancel()` removes the native requests. |
| `can_transform`, `can_transform_full` | `bool` or `(bool, str)` | Check availability; `return_debug_tuple=True` includes the diagnostic text. |
| `lookup_transform_core`, `lookup_transform_full_core` | `TransformStamped` | Query immediately through the core-compatible API. |
| `can_transform_core`, `can_transform_full_core` | `(bool, str)` | Immediate availability and diagnostic text. |
| `transform`, `transform_full` | Registered message type | Apply a transform using the registered TF2 message adapter. |
| `lookupVelocityCore`, `lookupVelocityFullCore` | `((vx, vy, vz), (wx, wy, wz))` | Velocity over an averaging interval, with optional reference frame and point. |
| `all_frames_as_yaml`, `all_frames_as_string` | `str` | Frame graph and buffer diagnostics. |
| `get_latest_common_time` | `rclpy.time.Time` | Latest common timestamp between two frames. |
| `set_transform`, `set_transform_static` | `bool` | Insert a transform shared by every consumer. |
| `clear`, `time_jump_callback` | `None` | Clear dynamic history for every consumer. |
| `_frameExists`, `_getFrameStrings` | `bool`, `list[str]` | Inspect known frame IDs. |
| `_allFramesAsDot`, `_chain` | `str`, `list[str]` | Graphviz frame graph or a frame chain. |

Environment settings and context ownership follow the
[C++ package](../shared_tf_buffer/README.md).
