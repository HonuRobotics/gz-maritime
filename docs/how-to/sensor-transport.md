# Publish cameras and lidars without the bridge

By default a vehicle's cameras and lidars reach ROS 2 the way every Gazebo
sensor does: Gazebo renders them, publishes them over gz-transport, and
`ros_gz_bridge` turns each message into a ROS 2 one. For a large image
that means a copy into a gz message, a serialisation, a second process
and a second copy. [gz_sensors_rosidl_buffer](https://github.com/HonuRobotics/gz_sensors_rosidl_buffer)
publishes them in ROS 2 straight from Gazebo's render thread instead, and
can leave the data in GPU memory for a node that processes it there.

## Pick the transport

Every launch that spawns vehicles takes `sensor_transport`:

| `sensor_transport` | Cameras and lidars | Needs |
|---|---|---|
| `bridge` (default) | Gazebo's sensors and `ros_gz_bridge` | nothing more |
| `cpu` | gz_sensors_rosidl_buffer, data in CPU memory | `gz_sensors_rosidl_buffer` |
| `gpu` | gz_sensors_rosidl_buffer, data left in GPU memory | the above, an NVIDIA GPU and `cuda_buffer` |

```bash
ros2 launch kai_bringup robotx_2026.launch.py sensor_transport:=gpu
ros2 launch kai_bringup multi_vehicle_demo.launch.py sensor_transport:=cpu
ros2 launch kai_bringup spawn_vehicle.launch.xml name:=boat sensor_transport:=cpu generator:=...
```

The launch fails at once if a package the transport needs is missing.

```{warning}
`cpu` and `gpu` are faster than the bridge only on a Gazebo with on demand
rendering (Gazebo Rotary, gazebosim/gz-sim#4405). Without it, as on Jetty,
which ROS 2 Lyrical ships, the plugin makes Gazebo update the scene at every
step: with the three RobotX vehicles and nobody listening, `cpu` runs at a
real time factor of about 0.5, against 1.0 with the bridge. The spawn then
prints a warning.
```

## What stays the same

- **Topics, types and frames.** The plugin names a sensor's topics as
  Gazebo does (`<topic>/image`, `camera_info`, `points`, ...), which is
  what the vehicles' bridge configs and the accessories use, so a node
  written for the bridge runs unchanged. If a vehicle's bridge config
  publishes a sensor topic under another ROS name, the spawn refuses the
  transport and says which topic, rather than rename it.
- **The camera effects.** The glare and the lens drops put a render pass
  on every camera the plugin renders a sensor with, and the underwater
  rendering draws the water in every camera, so the images are the same as
  Gazebo's. `kai_bringup`'s `test_effects_through_plugin` checks it, frame
  by frame, for each effect.
- **Everything else** (IMU, GPS, pressure, DVL, sonar, the hydrophones)
  stays on the bridge: the plugin makes rendered cameras and lidars only.

## Take GPU data in a node

In the `gpu` mode a subscriber that does nothing special gets a CPU copy and
works as before. One that wants the data on the GPU asks for it:

```cpp
rclcpp::SubscriptionOptions options;
options.acceptable_buffer_backends = "any";  // CUDA messages stay on the GPU
auto sub = node->create_subscription<sensor_msgs::msg::Image>(
  "/blueboat/zed/left/image", rclcpp::SensorDataQoS(), callback, options);
```

and reads `msg->data` through `cuda_buffer` (see the plugin's README).

## What it costs

Measured on the RobotX 2026 course with the three vehicles of `robotx_2026.launch.py`
(the BlueBoat's ZED2 and VLP-16, the BlueROV2's camera and forward sonar, the X500's
gimbal camera), every camera at 1280x720 and 30 Hz with glare, lens drops and the
pipeline, one subscriber of every sensor topic; Gazebo Rotary, an i7-12700K and an
RTX 3080:

| `sensor_transport` | Real time factor, capped | Uncapped | Image latency, median | Frames delivered |
|---|---|---|---|---|
| `bridge` | 0.49 | 0.54 | 58 ms | 20 % of the worst camera's |
| `cpu` | 0.52 | 0.59 | 40 ms | 14 % |
| `gpu`, a node that reads CUDA | 0.80 | 0.99 | 16 ms | all |
| `gpu`, a node that does not | 0.56 | 0.70 | 34 ms | 13 % |

The BlueBoat's stereo camera at that size is most of the load; the drone or the
submarine alone holds real time in the `gpu` mode. The camera effects cost little in
any mode.

The frames delivered are limited by the subscriber, one process reading every camera
in CPU memory with the sensor data QoS (best effort): in every row where it reads CPU
copies it gets a small share of the frames, and the one that reads CUDA gets them all,
so that column says more about such a subscriber than about the transport.

On Jetty, which Lyrical ships, there is no on demand rendering and the order is the
other way round for `cpu`: with the vehicles' own sensors, on a laptop, the bridge runs
at a real time factor of 1.00 with nobody listening and 0.57 with five subscribers;
`cpu`, 0.53 and 0.50.

## Limits

- Without on demand rendering the plugin is slower than the bridge (see
  the warning above).
- `cameras` and `camera_plugins` edit only the files in the instance's
  directory: a camera in a file the model includes from elsewhere stops the
  spawn rather than change that file.
- Viewing a camera in Gazebo's GUI image display goes through
  gz-transport: Gazebo then renders that camera a second time.
- The sonar, the DVL and the reference underwater camera
  (`gz_underwater_camera`) are not published by the plugin.
