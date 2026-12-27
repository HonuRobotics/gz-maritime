# Launch files

## `kai_bringup` `simulation.launch.xml`

The simulation part: Gazebo on the ocean, the GUI, and a bridge for
`/clock`. Names no vehicle.

| Argument | Default | Description |
|---|---|---|
| `world` | `open_water.sdf` | World file, by name on `GZ_SIM_RESOURCE_PATH` or as a full path. |
| `gazebo_gui` | `true` | Start the Gazebo GUI. |
| `use_composition` | `true` | Run the Gazebo server and the bridge as composable nodes in `ros_gz_container`. |

## `kai_bringup` `spawn_vehicle.launch.xml`

The spawn part for one instance of any vehicle: renders its files for the
name, spawns it, bridges its topics in its namespace and runs its
`robot_state_publisher` with its frame prefix. When the vehicle's generator
writes a `sonar_bridge.yaml` listing sonars, it starts `kai_sonar_bridge`
with it. Run once per instance while
the simulation runs.

| Argument | Default | Description |
|---|---|---|
| `name` | | Instance name: model name, topic prefix, ROS namespace and TF prefix. Letters, digits and underscores, starting with a letter. |
| `xacro` | | Model xacro, rendered with `name:=<name>` and, when a URDF is given, `urdf_uri:=file://<rendered URDF>`. A plain SDF file is copied as it is. |
| `bridge` | | Bridge config template with `@name@` where the name goes; a `/clock` entry is dropped. Optional. |
| `urdf` | | URDF, xacro or plain, for `robot_state_publisher`. Optional. |
| `generator` | | Instead of `xacro`: a command run as `<command> --name <name> --out-dir <dir>` that writes `model.sdf`, `ros_gz_bridge.yaml` and a URDF there. |
| `accessories` | empty | List of models to mount on the vehicle's frames; see [Mount an accessory](../tutorials/own-vehicle/accessories.md). |
| `x`, `y`, `z` | `0` | Spawn position [m]; z = 0 is the waterline. |
| `roll`, `pitch`, `yaw` | `0` | Spawn orientation [rad]. |
| `world` | empty | Name of the world to spawn into; empty picks the one running. |
| `instance_dir` | `$ROS_HOME/kai_bringup/<name>` | Where the instance's files are written; `~/.ros/kai_bringup/<name>` by default. It belongs to the instance: with `generator:=`, any `*.urdf`, `model.sdf`, `ros_gz_bridge.yaml` and `sonar_bridge.yaml` in it are removed first. |
| `use_composition` | `true` | Load the bridge and state publisher into `container_name`. |
| `container_name` | `ros_gz_container` | The simulation launch's container. |

## `kai_bringup` `multi_vehicle_demo.launch.py`

The simulation part plus one vehicle of each type through their own
generators: a BlueBoat, a BlueROV2 six metres ahead and one metre down, an
X500 on the landing pad. Needs bluerobotics_models and holybro_models in
the workspace. [Several vehicles on one ocean](../tutorials/worlds/several-vehicles.md)
walks through it.

| Argument | Default | Description |
|---|---|---|
| `world` | `sydney_regatta.sdf` | World file, as for the simulation launch, among those the demo has poses for: `sydney_regatta.sdf` (at the start point) or `open_water.sdf` (around the origin). |
| `gazebo_gui` | `true` | Start the Gazebo GUI. |
| `use_composition` | `true` | Run Gazebo, the bridges and the state publishers in one container. |

## `kai_bringup` `robotx_2026.launch.py`

The RobotX 2026 world plus a BlueBoat, a BlueROV2 Heavy and an X500 at the
pontoon of a course, with the sensors teams fielded: each vehicle from its
own generator and `config/robotx_2026/<vehicle>.yaml`, the boat's and the
X500's accessories from `config/robotx_2026/<vehicle>_accessories.yaml`.
Needs bluerobotics_models and holybro_models in the workspace.
[RobotX 2026](../tutorials/worlds/site-worlds.md#robotx-2026) lists what each carries.

| Argument | Default | Description |
|---|---|---|
| `course` | `a` | The course whose pontoon the vehicles start at: `a` to `d`. |
| `gazebo_gui` | `true` | Start the Gazebo GUI. |
| `use_composition` | `true` | Run Gazebo, the bridges and the state publishers in one container. |
| `vehicles` | `blueboat,bluerov2,x500` | The vehicles to spawn, comma separated. |
| `poses` | | Other start poses, `<vehicle>:<x>,<y>,<z>,<yaw>;...`, finite numbers, as at course `a` (moved with `course`); the others keep the pontoon. A pose for a vehicle not in `vehicles` is ignored, with a warning. |
| `config_dir` | | A directory of `<vehicle>.yaml` and `<vehicle>_accessories.yaml` to read instead of `config/robotx_2026/`. A vehicle without its `<vehicle>.yaml` stops the launch; one without its accessories file is spawned without them, with a warning. |
| `world` | `robotx_2026.sdf` | Another file of the course, for measurements. |

## `kai_custom_vehicle` `sim.launch.xml`

The simulation part plus one spawn of the custom USV, from the package's
own model xacro, bridge template and URDF. Takes the simulation part's
arguments, `name` (default `custom_usv`) and `x`, `y`, `z`, `roll`, `pitch`,
`yaw`.

## `kai_custom_vehicle` `rviz.launch.xml`

RViz on one instance in a running simulation: the fixed frame, the
description topic and the RobotModel display's TF Prefix all set to the
instance, with simulation time.

| Argument | Default | Description |
|---|---|---|
| `name` | `custom_usv` | Instance to look at. |
| `instance_dir` | `$ROS_HOME/kai_bringup/<name>` | Where the config is written, next to the instance's other files. |

## `kai_custom_vehicle` `display.launch.xml`

Shows the custom USV's URDF in RViz, with no Gazebo and no frame prefix.

| Argument | Default | Description |
|---|---|---|
| `gui` | `true` | Start `joint_state_publisher_gui` to move the propellers. |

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

## `instance_rviz.py`

What `rviz.launch.xml` runs:

```bash
ros2 run kai_custom_vehicle instance_rviz.py --name NAME --config BASE.rviz --out FILE
```

It writes the base RViz config pointed at the instance (fixed frame,
description topic, TF Prefix) to `FILE` and prints the path.
