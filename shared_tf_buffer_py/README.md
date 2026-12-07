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

- `lookup_transform` and `lookup_transform_full`
- `can_transform` and `can_transform_full`, with optional `return_debug_tuple=True`
- `transform` and `transform_full` for registered message types
- `all_frames_as_yaml`
- `set_transform`, `set_transform_static`, and `clear`, affecting all consumers

Environment settings and context ownership follow the
[C++ package](../shared_tf_buffer/README.md).
