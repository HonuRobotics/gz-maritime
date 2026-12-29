# First simulation

1. Start an open ocean world, 
2. Spawn a simple USV (provided in `gz-martime`)
3. Teleoperate the USV


Start from the [built workspace](setup.md) and exectute the commands in a terminal where you sourced `~/maritime_ws/install/setup.bash`.

## Launch `open_water` world

```bash
ros2 launch kai_bringup simulation.launch.xml
```

```{figure} images/open-water.jpg
:alt: A calm, rippled ocean stretching to the horizon under a pale sky, with no vehicles

The `open_water` world at its default, calm sea state.
```

Gazebo opens the `open_water` world: a calm sea, a sky and a landing pad. No
vehicle is part of this world; vehicles are added to it. 

The example launch file (% CLAUDE: link) is a minimal implementation that users can extend.  The launch file exposes a few arguments such as the chosen SDF world, GUI (on/off) and whether to use composable nodes (% CLAUDE: link to ROS info on composable notes).


Stop the simulation with Ctrl+C before the next example, which will re-launch Gazebo.

## Launch `open_water` world and spawn the a USV

```bash
ros2 launch kai_custom_vehicle sim.launch.xml
```

```{figure} images/custom-usv.jpg
:alt: The custom USV, a twin-hull boat with a gray deck, floating on the ocean

The custom USV floating at its waterline.
```

The **custom USV** is a 1 m catamaran made for these docs. The world file
doesn't mention it: the boat's own model marks the shapes that float it
([how that works](../explanation/world-and-vehicle.md#floating-vehicles-the-world-doesnt-know)).

% CLAUDE: Color commantary on the example.  How is the USV build (xacro?), what plugins are added (with internal links to learn more)

Check the ROS2 network from a second terminal:

```bash
gz model -m custom_usv -p          # z close to 0: floating at the waterline
ros2 topic list | grep custom_usv  # propeller commands and sensors
```


## Teleoperate

Each propeller takes a command between -1 and 1: the fraction of its full
thrust to apply, 1 full ahead, -1 full astern, 0 stop. It keeps the last
command it got until a new one arrives. Drive with one terminal per
propeller, both sourced, and start the second right after the first.

Terminal 1, the port propeller:

```bash
ros2 topic pub -r 5 /custom_usv/motor_port/cmd std_msgs/msg/Float64 "{data: 0.25}"
```

Terminal 2, the starboard propeller:

```bash
ros2 topic pub -r 5 /custom_usv/motor_stbd/cmd std_msgs/msg/Float64 "{data: 0.25}"
```

The boat turns for the moment only one propeller pushes, then moves straight
ahead. Two different values turn it. To stop, Ctrl+C both, then send `0.0`
once to each:

```bash
ros2 topic pub --once /custom_usv/motor_port/cmd std_msgs/msg/Float64 "{data: 0.0}"
ros2 topic pub --once /custom_usv/motor_stbd/cmd std_msgs/msg/Float64 "{data: 0.0}"
```

```{warning}
Commands **latch**: a propeller keeps its last command until it gets a new
one. Ctrl+C alone does not stop the boat, `0.0` does; and the longer the
second command waits, the further the boat turns before it goes straight.
```

## View in RVIZ

In parallel with the running simulation

```bash
ros2 launch kai_custom_vehicle rviz.launch.xml
```

```{figure} images/custom-usv-rviz.jpg
:alt: RViz showing the custom USV as an orange twin-hull model over a grid, with the Displays panel listing a RobotModel whose description topic is /custom_usv/robot_description and whose TF Prefix is custom_usv

The custom USV in RViz, on the config the launch writes for it.
```

RViz shows the boat and its frames (coordinate systems). In a simulation every frame carries the
boat's name (`custom_usv/base_link`) and the description is published in
the boat's namespace, so the launch starts RViz on a config pointed at that
instance, with simulation time. For another boat, pass its name:
`name:=boat_b`.

## Spawn a second boat

While the first one runs, put another on the ocean from a new terminal.
gz-maritime's spawn launch takes a name and the vehicle's three files:

```bash
ros2 launch kai_bringup spawn_vehicle.launch.xml name:=boat_b y:=4 \
  xacro:=$(ros2 pkg prefix --share kai_custom_vehicle)/models/custom_usv/model.sdf.xacro \
  bridge:=$(ros2 pkg prefix --share kai_custom_vehicle)/config/ros_gz_bridge.yaml.in \
  urdf:=$(ros2 pkg prefix --share kai_custom_vehicle)/urdf/custom_usv.urdf.xacro
```

A second, identical boat appears 4 m to the left of the first, and the
command returns once it is in: its bridge and state publisher run inside
the simulation's process. Each boat has its own topics, so the same two
terminals as in [Drive it](#drive-it), on `boat_b`'s topics, drive only that boat.
Terminal 1:

```bash
ros2 topic pub -r 5 /boat_b/motor_port/cmd std_msgs/msg/Float64 "{data: 0.25}"
```

Terminal 2:

```bash
ros2 topic pub -r 5 /boat_b/motor_stbd/cmd std_msgs/msg/Float64 "{data: 0.25}"
```

A third boat is the same spawn command with another name.

## Make waves

The sea state can change while the simulation runs
([its range](../reference/services-and-topics.md#examples)):

```bash
gz service -s /world/default/wave/set_parameters --reqtype gz.msgs.Param \
  --reptype gz.msgs.Boolean --timeout 2000 \
  --req 'params {key: "sea_state" value {type: INT32 int_value: 3}}'
```

The waves pass through the hulls instead of lifting the boats. That is
expected for now: see
[Waves and physics today](../explanation/waves.md#waves-and-physics-today).
[Change the sea state](environment/sea-state.md) floats a BlueBoat on the waves.

## Next

- [Sensors](sensors/index.md): sonar, an acoustic pinger and an underwater camera.
- [Autopilots](autopilot/index.md): run a vehicle under ArduPilot or PX4.
- [Several vehicles on one ocean](worlds/several-vehicles.md): a boat, an
  ROV and a drone in one simulation, each commanded on its own.
- [Sail the competition sites](worlds/site-worlds.md): the same boat on
  five real venues, from a rowing lake to the RobotX 2026 bay in Singapore.
- [Dive in the aquatic center](worlds/site-worlds.md#dive-in-the-aquatic-center): an indoor pool
  with a 15 m pit, for the BlueROV2 and the BlueBoat.
- [The custom USV](../reference/vehicles/custom-usv.md): its topics, frames and
  files.
- [Bring your own vehicle](../how-to/own-vehicle/index.md): build a vehicle like it.
