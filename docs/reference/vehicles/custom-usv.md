# Custom USV

```{figure} ../../tutorials/images/custom-usv.jpg
:alt: The custom USV, a twin-hull boat with a gray deck, floating on the ocean

The custom USV.
```

A small twin-hull surface vehicle made for these docs. It is deliberately
plain (box hulls, two propellers, five sensors) so that every file behind
it is a short read, and you can copy its package, `kai_custom_vehicle`, as
the starting point for your own vehicle.

| | |
|---|---|
| Size | 1.0 m long, 0.65 m wide |
| Mass | 12.1 kg: 12 kg hull and deck, plus 0.05 kg per propeller |
| Draft | 3.9 cm |
| Propulsion | Two propellers, steered by thrust difference; up to 20 N ahead and 15 N astern each, commanded as a fraction of that |
| Sensors | IMU, magnetometer, GPS, anemometer, acoustic receiver |

To run it and drive it, see [First simulation](../../tutorials/first-simulation.md)
and [Spawn and drive](../../how-to/own-vehicle/spawn-and-drive.md).

## Launch arguments

```bash
ros2 launch kai_custom_vehicle sim.launch.xml name:=boat_a y:=2
```

- `name` is the instance name; `rviz.launch.xml` takes it too.
- `x`, `y`, `z`, `roll`, `pitch` and `yaw` set where it starts; z = 0 is the waterline.
- `world` picks the [world](../worlds.md), and `gazebo_gui:=false` runs without the GUI.

Every argument, with its default, is documented in [`sim.launch.xml`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/kai_custom_vehicle/launch/sim.launch.xml) and listed by `ros2 launch kai_custom_vehicle sim.launch.xml --show-args`.

## Topics

For the instance `custom_usv`; another name replaces the prefix.

| ROS topic | Type | Direction | What |
|---|---|---|---|
| `/custom_usv/motor_port/cmd` | `std_msgs/msg/Float64` | to Gazebo | Port propeller command, a fraction of full thrust in [-1, 1] |
| `/custom_usv/motor_stbd/cmd` | `std_msgs/msg/Float64` | to Gazebo | Starboard propeller command, likewise |
| `/custom_usv/motor_port/cmd/ang_vel` | `std_msgs/msg/Float64` | from Gazebo | Port propeller speed [rad/s] |
| `/custom_usv/motor_stbd/cmd/ang_vel` | `std_msgs/msg/Float64` | from Gazebo | Starboard propeller speed [rad/s] |
| `/custom_usv/imu` | `sensor_msgs/msg/Imu` | from Gazebo | 50 Hz, in `custom_usv/imu_link` |
| `/custom_usv/magnetometer` | `sensor_msgs/msg/MagneticField` | from Gazebo | 50 Hz, in `custom_usv/imu_link` |
| `/custom_usv/navsat` | `sensor_msgs/msg/NavSatFix` | from Gazebo | 5 Hz, in `custom_usv/gps_link` |
| `/custom_usv/anemometer` | `geometry_msgs/msg/TwistStamped` | from Gazebo | 10 Hz, the apparent wind (linear part, m/s) in `custom_usv/gps_link` |
| `/custom_usv/acoustic_receiver` | `ros_gz_interfaces/msg/ParamVec` | from Gazebo | One message per ping heard, in `custom_usv/hydrophone_link` |
| `/custom_usv/acoustic_receiver/set` | `ros_gz_interfaces/msg/ParamVec` | to Gazebo | Retunes the receiver: `frequency` and `bandwidth` [Hz] |
| `/custom_usv/joint_states` | `sensor_msgs/msg/JointState` | from Gazebo | Propeller joint angles |
| `/clock` | `rosgraph_msgs/msg/Clock` | from Gazebo | Simulation time, bridged once by the simulation launch |

`/custom_usv/robot_state_publisher` turns the joint states into `/tf`,
publishes the fixed frames on `/tf_static`, all prefixed `custom_usv/`,
and latches the URDF on `/custom_usv/robot_description`, which is where
RViz reads it.

## Frames

```{figure} ../../how-to/images/usv-frames.svg
:alt: Top view of the custom USV with base_link at the center, imu_link above it, gps_link toward the stern and the two propeller joints at the stern of each hull
:width: 100%

The custom USV's frames, to scale. `base_link`'s origin sits on the
waterline. In a simulation each carries the instance name:
`custom_usv/base_link`.
```

## What it is made of

One package, `kai_custom_vehicle`. The Blue Robotics vehicles split the same
files into a description package and a Gazebo package; here they sit side by
side, because there are only a handful:

```{mermaid}
flowchart TB
  subgraph pkg["kai_custom_vehicle"]
    D["urdf/dimensions.xacro"]
    X["urdf/custom_usv.urdf.xacro"]
    W["models/custom_usv/model.sdf.xacro"]
    T["config/ros_gz_bridge.yaml.in"]
    R["rviz/custom_usv.rviz"]
    S["launch/sim.launch.xml"]
    Z["launch/rviz.launch.xml<br/>scripts/instance_rviz.py"]
  end
  subgraph kb["kai_bringup"]
    SIM["simulation.launch.xml"]
    L["spawn_vehicle.launch.xml<br/><i>one instance name</i>"]
  end
  D --> X
  D --> W
  X -->|urdf:=| L
  W -->|xacro:=| L
  T -->|bridge:=| L
  L --> M["model.sdf, robot.urdf, ros_gz_bridge.yaml<br/><i>rendered per name</i>"]
  S -->|includes| SIM
  S -->|includes| L
  R --> Z
```

- **`urdf/`** is the URDF: shape, mass, joints and frames, with nothing
  Gazebo-specific and no instance name in it.
  [Describe the vehicle](../../how-to/own-vehicle/vehicle-description.md) walks through it.
- **`models/custom_usv/`** is the simulation model: the URDF plus the marked
  displacement volume, thrusters, damping and sensors, for one instance
  name. With `config/ros_gz_bridge.yaml.in`, the bridge template, it is what
  the spawn launch renders for each instance; the build renders the default
  one, so `model://custom_usv` works in plain `gz sim` too.
  [Compose the Gazebo model](../../how-to/own-vehicle/gazebo-composition.md) and
  [Spawn and drive](../../how-to/own-vehicle/spawn-and-drive.md) walk through them.
- **`launch/`** holds the conveniences: `sim` (the simulation part plus one
  spawn), `rviz` (RViz on one instance, on a config `instance_rviz.py`
  writes for its name) and `display` (the URDF alone).

## Limitations

- The hydrodynamic damping values are placeholders, not measured.
- The IMU, magnetometer and GPS are ideal: no noise, no bias, no drift.
- It floats on the flat water level: waves are drawn but don't move it yet.
