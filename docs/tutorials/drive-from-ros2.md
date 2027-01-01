# Drive a vehicle from ROS 2

1. Look at what the custom USV publishes and what it listens to
2. Write a short Python node that holds a heading while the boat moves ahead
3. Change the heading while the node runs

It starts from [First simulation](first-simulation.md), and every terminal is sourced. The node takes the place of the two `ros2 topic pub` terminals there.

## Launch the custom USV

```bash
ros2 launch kai_custom_vehicle sim.launch.xml
```

## Look at the topics

The node publishes two topics, the propeller commands from [Teleoperate](first-simulation.md#teleoperate), and reads one, the IMU. In a second terminal, see what the IMU sends:

```bash
ros2 topic echo --once /custom_usv/imu
```

The message has the boat's orientation as a quaternion, with its angular velocity and linear acceleration, in the frame `custom_usv/imu_link`: `x` forward, `y` to port, `z` up. The node uses the yaw of that orientation, which grows as the boat turns to port. Yaw is 0 at the heading the boat was spawned with, not at north. In this launch the boat starts facing east, so 90 is north. For a boat spawned with a `yaw:=` of its own, in radians, add that to get the heading counterclockwise from east.

The other topics are listed in [Custom USV](../reference/vehicles/custom-usv.md#topics).

## Write the node

Save this as `heading.py`, in any directory:

```python
import math

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64


class HeadingHold(Node):

    def __init__(self):
        super().__init__('heading_hold', namespace='custom_usv')
        self.declare_parameter('heading', 90.0)  # degrees, counterclockwise
        self.declare_parameter('thrust', 0.3)    # ahead, fraction of full
        self.declare_parameter('gain', 1.0)      # thrust fraction per radian
        self.port = self.create_publisher(Float64, 'motor_port/cmd', 10)
        self.stbd = self.create_publisher(Float64, 'motor_stbd/cmd', 10)
        self.create_subscription(Imu, 'imu', self.on_imu, 10)

    def on_imu(self, msg):
        q = msg.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        error = math.radians(self.get_parameter('heading').value) - yaw
        error = math.atan2(math.sin(error), math.cos(error))  # the short way around
        turn = self.get_parameter('gain').value * error
        ahead = self.get_parameter('thrust').value
        self.drive(ahead - turn, ahead + turn)
        self.get_logger().info(
            f'yaw {math.degrees(yaw):.1f}, error {math.degrees(error):.1f}',
            throttle_duration_sec=1.0)

    def drive(self, port, stbd):
        self.port.publish(Float64(data=max(-1.0, min(1.0, port))))
        self.stbd.publish(Float64(data=max(-1.0, min(1.0, stbd))))


# Leave Ctrl+C to Python, so the node can still publish after it.
rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
node = HeadingHold()
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    node.drive(0.0, 0.0)
    node.port.wait_for_all_acked(Duration(seconds=1))
    node.stbd.wait_for_all_acked(Duration(seconds=1))
```

- Each IMU message triggers one pair of commands. The IMU runs on simulation time, so the control rate follows the simulation and the node needs no clock.
- The error is wrapped to ±180 degrees, so the boat turns the short way around. A positive error is a turn to port: more starboard thrust, less port.
- The propellers keep their last command, so on Ctrl+C the node sends `0.0` to both and waits until the bridge has received it. By default rclpy shuts down on Ctrl+C before the node can publish, which is why the script handles the signal itself.

## Run it

```bash
python3 heading.py
```

The boat moves ahead while it turns to port, and settles on 90 degrees:

```text
[custom_usv.heading_hold]: yaw -0.0, error 90.0
[custom_usv.heading_hold]: yaw 19.2, error 70.8
[custom_usv.heading_hold]: yaw 38.0, error 52.0
...
[custom_usv.heading_hold]: yaw 89.0, error 1.0
[custom_usv.heading_hold]: yaw 89.5, error 0.5
```

It is within 2 degrees after about 9 s of simulation time, with no overshoot.

## Change the heading

The heading is a ROS parameter. Set it from another terminal, with a decimal point, since the parameter is a float:

```bash
ros2 param set /custom_usv/heading_hold heading 170.0
```

Once it settles, cross ±180:

```bash
ros2 param set /custom_usv/heading_hold heading -170.0
```

The boat turns 20 degrees to port, not 340 to starboard. `thrust` and `gain` change the same way.

Stop the node with Ctrl+C: the propellers stop and the boat coasts to rest.

## Drive another boat

The node's topics are relative to its namespace, which is the boat's name. For a second custom USV called `boat_b` ([Spawn a second boat](worlds/several-vehicles.md#spawn-a-second-boat)):

```bash
python3 heading.py --ros-args -r __ns:=/boat_b
```

Next:

- [Custom USV](../reference/vehicles/custom-usv.md#topics): the GPS and the other sensors to build on.
- [`pinger_homing.py`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/kai_custom_vehicle/scripts/pinger_homing.py): a fuller node, which steers to an acoustic pinger ([Locating pinger](sensors/acoustic-pingers.md)).
- [Current](environment/current.md): the boat holds its heading, not its track, so a current carries it sideways.
- [Autopilots](autopilot/index.md): leave the control loops to ArduPilot or PX4.
