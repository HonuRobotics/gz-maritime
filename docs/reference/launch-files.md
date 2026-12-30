# Launch files

The arguments of a launch file, with their defaults, are documented in the file itself. To list them all, add `--show-args`:

```bash
ros2 launch kai_bringup spawn_vehicle.launch.xml --show-args
```

## `kai_bringup` `simulation.launch.xml`

The simulation part: Gazebo on the ocean, the GUI, and a bridge for `/clock` and the world's wind, ocean current and water optics topics. Names no vehicle.

```bash
ros2 launch kai_bringup simulation.launch.xml world:=sydney_regatta.sdf
```

- `world` picks the [world](worlds.md), by name or as a full path.
- `gazebo_gui:=false` runs without the GUI.

Source: [`simulation.launch.xml`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/kai_bringup/launch/simulation.launch.xml)

## `kai_bringup` `spawn_vehicle.launch.xml`

The spawn part for one instance of any vehicle: renders its files for the
name, spawns it, bridges its topics in its namespace and runs its
`robot_state_publisher` with its frame prefix. When the vehicle's generator
writes a `sonar_bridge.yaml` listing sonars, it starts `kai_sonar_bridge`
with it. Run once per instance while
the simulation runs.

```bash
ros2 launch kai_bringup spawn_vehicle.launch.xml name:=boat_a y:=2 \
  xacro:=$(ros2 pkg prefix --share kai_custom_vehicle)/models/custom_usv/model.sdf.xacro \
  bridge:=$(ros2 pkg prefix --share kai_custom_vehicle)/config/ros_gz_bridge.yaml.in \
  urdf:=$(ros2 pkg prefix --share kai_custom_vehicle)/urdf/custom_usv.urdf.xacro
```

- `name` is the instance name: model name, topic prefix, ROS namespace and TF prefix.
- `xacro`, `bridge` and `urdf` are the vehicle's own files, as in [Spawn an instance](../how-to/own-vehicle/spawn-and-drive.md#spawn-an-instance).
- `generator` takes the place of those three for a vehicle that writes its files with a script, as in [Other vehicles](../how-to/own-vehicle/spawn-and-drive.md#other-vehicles).
- `accessories` is a list of models to mount on the vehicle; see [Mount an accessory](../how-to/own-vehicle/accessories.md).
- `sensor_transport` is how the cameras and lidars reach ROS 2: `bridge` (`ros_gz_bridge`, the default), or `cpu` / `gpu` (gz_sensors_rosidl_buffer, data in CPU or GPU memory); see [Publish cameras and lidars without the bridge](../how-to/sensor-transport.md).
- `cameras` sets every camera's size and rate, `<width>x<height>@<hz>`, for measurements; empty keeps the vehicle's.
- `camera_plugins` is a file of `<plugin>` elements (camera effects) added to every camera sensor.
- `x`, `y`, `z`, `roll`, `pitch` and `yaw` place the vehicle; z = 0 is the waterline.

The instance's files are written to `instance_dir`. With `generator:=`, the vehicle files an earlier run left there are removed first.

Source: [`spawn_vehicle.launch.xml`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/kai_bringup/launch/spawn_vehicle.launch.xml)

## `kai_bringup` `multi_vehicle_demo.launch.py`

The simulation part plus one vehicle of each type through their own
generators: a BlueBoat, a BlueROV2 six meters ahead and one meter down, an
X500 on the landing pad. Needs bluerobotics_models and holybro_models in
the workspace. [Multiple vehicles and domains](../tutorials/worlds/several-vehicles.md)
walks through it.

```bash
ros2 launch kai_bringup multi_vehicle_demo.launch.py world:=open_water.sdf
```

- `world` picks one of the worlds the demo has start poses for, the Sydney regatta lake or the open water.
- `sensor_transport`, `cameras` and `camera_plugins` do what the spawn launch's arguments of those names do, for every vehicle.

Source: [`multi_vehicle_demo.launch.py`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/kai_bringup/launch/multi_vehicle_demo.launch.py)

## `kai_bringup` `robotx_2026.launch.py`

The RobotX 2026 world plus a BlueBoat, a BlueROV2 Heavy and an X500 at the
pontoon of a course, with the sensors teams fielded: each vehicle from its
own generator and `config/robotx_2026/<vehicle>.yaml`, the boat's and the
X500's accessories from `config/robotx_2026/<vehicle>_accessories.yaml`.
Needs bluerobotics_models and holybro_models in the workspace.
[RobotX 2026](competition-sites.md#robotx-2026) lists what each carries.

```bash
ros2 launch kai_bringup robotx_2026.launch.py course:=c vehicles:=blueboat,x500
```

- `course` picks the course whose pontoon the vehicles start at.
- `vehicles` picks which of the three to spawn.
- `poses` starts vehicles elsewhere than the pontoon.
- `config_dir` reads the vehicles' configs and accessories from a directory of your own.
- `sensor_transport`, `cameras` and `camera_plugins` do what the spawn launch's arguments of those names do, for every vehicle.

Source: [`robotx_2026.launch.py`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/kai_bringup/launch/robotx_2026.launch.py)

## `kai_custom_vehicle` `sim.launch.xml`

The simulation part plus one spawn of the custom USV, from the package's
own model xacro, bridge template and URDF.

```bash
ros2 launch kai_custom_vehicle sim.launch.xml name:=boat_a y:=2
```

It takes the simulation part's arguments, and the instance's `name` and pose.

Source: [`sim.launch.xml`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/kai_custom_vehicle/launch/sim.launch.xml)

## `kai_custom_vehicle` `rviz.launch.xml`

RViz on one instance in a running simulation: the fixed frame, the
description topic and the RobotModel display's TF Prefix all set to the
instance, with simulation time.

```bash
ros2 launch kai_custom_vehicle rviz.launch.xml name:=boat_a
```

- `name` is the instance to look at.

Source: [`rviz.launch.xml`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/kai_custom_vehicle/launch/rviz.launch.xml)

## `kai_custom_vehicle` `display.launch.xml`

Shows the custom USV's URDF in RViz, with no Gazebo and no frame prefix.

```bash
ros2 launch kai_custom_vehicle display.launch.xml
```

- `gui:=false` leaves out `joint_state_publisher_gui`, whose sliders move the propellers.

Source: [`display.launch.xml`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/kai_custom_vehicle/launch/display.launch.xml)

## `instantiate_vehicle.py`

What the spawn launch runs to produce an instance's files. You can also run
it on its own:

```bash
ros2 run kai_bringup instantiate_vehicle.py --name NAME --out-dir DIR \
  --xacro FILE [--bridge FILE] [--urdf FILE]
ros2 run kai_bringup instantiate_vehicle.py --name NAME --out-dir DIR --generator CMD
```

It writes `model.sdf` and, when given, `ros_gz_bridge.yaml` (without
`/clock`) and `robot.urdf` for the instance `NAME` into `DIR`.
`--sensor-transport cpu|gpu`, `--cameras WxH@HZ` and `--camera-plugins FILE`
do what the spawn launch's arguments of those names do.

## `instance_rviz.py`

What `rviz.launch.xml` runs:

```bash
ros2 run kai_custom_vehicle instance_rviz.py --name NAME --config BASE.rviz --out FILE
```

It writes the base RViz config pointed at the instance (fixed frame,
description topic, TF Prefix) to `FILE` and prints the path.
