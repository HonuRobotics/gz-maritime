# Several vehicles on one ocean

One simulation, three vehicles of three kinds, each one commanded on its
own. This walkthrough runs the multi vehicle demo on the Sydney Regatta
lake and shows what to look at: the ROS graph of each vehicle under its
name, a sensor and an actuator of one vehicle, a gamepad bound to one
vehicle, and a second copy of a vehicle joining the others.

```{figure} ../../how-to/images/several-vehicles.jpg
:alt: The BlueBoat afloat on the Sydney Regatta course, the BlueROV2 surfaced in front of it and the X500 hovering beyond, the wooded shore behind

The BlueBoat, the BlueROV2 and the X500 together on the Sydney Regatta
course.
```

You need [bluerobotics_models](https://github.com/HonuRobotics/bluerobotics_models)
and [holybro_models](https://github.com/HonuRobotics/holybro_models) built
in the workspace, and every terminal sourced. The Sydney site downloads
from Fuel the first time it loads, about 12 MB.

## 1. Bring it up

```bash
ros2 launch kai_bringup multi_vehicle_demo.launch.py
```

Gazebo opens on the lake. The launch is nothing more than the simulation
launch followed by the spawn launch three times, one per vehicle, each
through the vehicle's own generator with a name and a pose: `blueboat` at
the waterline off the start point, `bluerov2` six metres ahead and one
metre under, `x500` on the landing pad. Nothing in it is specific to these
three: any vehicle joins the same way
([Spawn and drive](../own-vehicle/spawn-and-drive.md)). `world:=open_water.sdf` runs the
same demo around the origin of the open water world; the demo knows where
to put its vehicles in those two worlds.

## 2. One name each

Every instance goes by one name, which is its Gazebo model name, its topic
prefix, its ROS namespace and its TF prefix. That is what keeps three
vehicles apart. See it in the graph:

```bash
ros2 node list
```

```text
/blueboat/robot_state_publisher
/blueboat/ros_gz_bridge
/bluerov2/robot_state_publisher
/bluerov2/ros_gz_bridge
/gz_server
/ros_gz_bridge
/ros_gz_container
/x500/robot_state_publisher
/x500/ros_gz_bridge
```

Each vehicle has its own bridge and state publisher in its namespace. The
bridge at the root is the simulation launch's, and it carries `/clock`
alone; the vehicles' bridges drop their clock entries, so the clock has one
publisher:

```bash
ros2 topic info /clock
```

The topics follow the same rule:

```bash
ros2 topic list | grep '^/x500/'
```

```text
/x500/air_pressure
/x500/command/motor_speed
/x500/gps/fix
/x500/imu
/x500/joint_states
/x500/mag
/x500/robot_description
```

The boat has `/blueboat/prop_port/cmd`, `/blueboat/prop_stbd/cmd`,
`/blueboat/ping/range` and its joint states; the ROV its six
`/bluerov2/thruster_N/cmd` and its camera. Sensor topics are bridged
lazily, so a sensor shows up in the list once something subscribes to it.
The frames carry the name too, in TF and in every message header:

```bash
ros2 run tf2_ros tf2_echo blueboat/base_link blueboat/ping_beam
```

## 3. Read a sensor

The X500's barometer, which works because the world runs the air pressure
system:

```bash
ros2 topic echo --once /x500/air_pressure
```

The header's `frame_id` is `x500/base_link`: the frame of the instance, not
a bare link name, so two X500s would never share a frame. The boat's sonar
looks down in `blueboat/ping_beam` and finds nothing, because the lake's
mesh has no bottom under the water, so its range reads infinite; the ROV's
camera looks through the water:

```bash
ros2 topic echo --once /blueboat/ping/range
ros2 run rqt_image_view rqt_image_view /bluerov2/camera/image
```

## 4. Command an actuator

The boat's propellers take a fraction of full thrust in [-1, 1] on their
command topics. Half ahead on both, one terminal each:

```bash
ros2 topic pub -r 5 /blueboat/prop_port/cmd std_msgs/msg/Float64 "{data: 0.5}"
```

```bash
ros2 topic pub -r 5 /blueboat/prop_stbd/cmd std_msgs/msg/Float64 "{data: 0.5}"
```

The boat moves off along the shore; the ROV and the X500 stay where they
are, because nothing they listen to changed. Stop both publishers, then
send `0.0` the same way to stop the boat. The ROV's thrusters take the same
command on `/bluerov2/thruster_1/cmd` and its siblings, and the X500's
rotors take one speed per rotor:

```bash
ros2 topic pub --once /x500/command/motor_speed actuator_msgs/msg/Actuators "{velocity: [700, 700, 700, 700]}"
```

They spin, and with no flight controller in the loop that is all they do.

## 5. Drive one with a gamepad

The teleop stack of bluerobotics_models binds to one instance and runs
under its name ([Teleoperate with a gamepad](https://honurobotics.github.io/bluerobotics_models/lyrical/how-to/teleop.html)).
The demo's boat is `blueboat`, which is the stack's default for that
vehicle:

```bash
ros2 launch bluerobotics_teleop teleop.launch.py vehicle:=blueboat
```

Hold RB and push the right stick. Stop it and bind the same pad to the ROV:

```bash
ros2 launch bluerobotics_teleop teleop.launch.py vehicle:=bluerov2
```

Each stack publishes only under its name, `/blueboat/cmd_vel` and the two
motor commands, or `/bluerov2/cmd_vel` and the six thruster commands, so
the pad never reaches the other vehicle.

## 6. Add a second boat

Two of a kind work the same way as two kinds. While the demo runs, spawn
another BlueBoat beside the first under a new name:

```bash
ros2 launch kai_bringup spawn_vehicle.launch.xml name:=boat_b x:=-536 y:=158 yaw:=1 \
  generator:="$(ros2 pkg prefix blueboat_gazebo)/lib/blueboat_gazebo/configure_vehicle.py --config $(ros2 pkg prefix --share blueboat_description)/config/blueboat.yaml"
```

It gets `/boat_b/...` topics, `/boat_b/ros_gz_bridge`, `boat_b/` frames.
Drive it with the pad, bound by name:

```bash
ros2 launch bluerobotics_teleop teleop.launch.py vehicle:=blueboat name:=boat_b
```

The first boat sits still. A third boat is the same two commands with
another name.

## 7. Change the sea

The lake is a rowing course, so keep the sea state between 0 and 2
([Sail the competition sites](site-worlds.md)):

```bash
gz service -s /world/default/wave/set_parameters --reqtype gz.msgs.Param \
  --reptype gz.msgs.Boolean --timeout 2000 \
  --req 'params {key: "sea_state" value {type: INT32 int_value: 2}}'
```

## What to know

- **The demo is also a test.** `kai_bringup`'s end to end test runs it
  headless on the open water world and checks where each vehicle sits, the
  namespaced nodes and topics, the single clock publisher, the TF prefixes,
  and that a command on the boat moves the boat alone.
- **Waves are drawn, not felt.** The vehicles float on the flat water level;
  the moving surface does not lift them yet
  ([Waves and physics today](../own-vehicle/index.md#waves-and-physics-today)).
- **The X500 does not fly.** It has no flight controller here; its rotors
  spin on command and it stays on the pad. Autopilots are a separate topic.
- **Composition must match.** The spawn launch loads its nodes into the
  simulation launch's container. Run both with the same `use_composition`,
  or a spawn waits for a container that never comes.
- **Several simulations** side by side need their own `GZ_PARTITION` and
  `ROS_DOMAIN_ID` each; several vehicles in one simulation need none of
  that.

## The BlueBoat and BlueROV2: names, topics and several simulations

### One name per instance

Every instance of a vehicle goes by one name, which is at once its Gazebo
model name and its topic namespace (`/<name>/...` for every sensor and
thruster topic, on both the Gazebo and the ROS side). A name is letters,
digits and underscores, starting with a letter, because it also has to be a
valid ROS name; the generator refuses anything else.

The launch argument is the name. `sim.launch.xml` always passes `name:=`,
`blueboat` or `bluerov2` by default, to `configure_vehicle.py --name`, which
applies it to the config before generating the artifacts (the config
actually used is written next to them as `vehicle.yaml`), so the model
name, the plugin topics and the bridge cannot disagree. A `topic_namespace`
in a custom config is therefore overridden by the launch; it only names the
instance when the generator runs without `--name`. `x`, `y`, `z`, `roll`,
`pitch` and `yaw` place the instance:

```bash
ros2 launch blueboat_gazebo sim.launch.xml name:=boat_b x:=4 yaw:=1.57
```

Joint states are bridged as `/<name>/joint_states`, and every TF frame and
sensor `frame_id` carries `<name>/` in front, so two instances have separate
TF trees. The node names of bluerobotics_models' own launch
(`robot_state_publisher`, `ros_gz_bridge`) carry no instance name, since
that launch runs one vehicle; gz-maritime's spawn launch, below, runs each
instance's nodes in its namespace.

#### Topic overrides under the name

Per part, `topic`, `gz_topic` and `ros_topic` in the config still override
the base name, and the override goes under the instance name too, so two
instances of one config never share a topic: `topic: sonar` on the Ping of
`boat_b` gives `/boat_b/sonar/range`. An override that starts with a slash
is used as given, and is then shared by every instance.

```{note}
Before this rule, a relative override replaced the namespace: `topic: sonar`
gave `/sonar/range`. A config written that way, or one that spelled the
namespace out (`gz_topic: blueboat/ping_raw`), now gets the namespace in
front of it. To keep an absolute topic, start it with a slash.
```

`extra_bridge_topics` are appended to the bridge config verbatim, so they
are shared by every instance too.

### A second instance in the same world

`sim.launch.xml` starts a Gazebo server of its own, so running it twice gives
two simulations, not two boats. Several instances share one world through
gz-maritime, whose simulation launch names no vehicle and whose spawn launch
adds any vehicle by name and pose, running this generator for it. In one
terminal, the ocean:

```bash
ros2 launch kai_bringup simulation.launch.xml
```

In another terminal, one command per boat:

```bash
boat="$(ros2 pkg prefix blueboat_gazebo)/lib/blueboat_gazebo/configure_vehicle.py --config $(ros2 pkg prefix --share blueboat_description)/config/blueboat.yaml"
ros2 launch kai_bringup spawn_vehicle.launch.xml name:=boat_a y:=4 generator:="$boat"
ros2 launch kai_bringup spawn_vehicle.launch.xml name:=boat_b y:=-4 yaw:=1.57 generator:="$boat"
```

Each boat gets its topics under its name, its own bridge and
`robot_state_publisher` in its namespace, and its own TF prefix; the clock
is bridged once by the simulation launch, which drops the `/clock` entry
this bridge config carries. A controller binds to one boat through those
topics: the [teleop stack](https://honurobotics.github.io/bluerobotics_models/lyrical/how-to/teleop.html#a-named-instance-or-two) takes
`name:=boat_b` and runs under `/boat_b`, so a second stack on a second
gamepad drives `boat_a` alongside it. The boats float there under any name because
their displacement collisions are marked ([Buoyancy](https://honurobotics.github.io/bluerobotics_models/lyrical/design/buoyancy.html)).
In bluerobotics_models' flat-water worlds, buoyancy is enabled by model name
(`<enable>blueboat::hull_displacement</enable>`), so a renamed instance
needs its own `<enable>` line in a copy of the world. `blueboat_waves.sdf`
floats the marked collisions of any model, so there any name floats.

### Several simulations

To run several **simulations** side by side instead, give each Gazebo
instance its own `GZ_PARTITION` and each ROS graph its own `ROS_DOMAIN_ID`.

## Several X500s

Every instance of the vehicle goes by one name, which is at once its
Gazebo model name, its topic namespace (`/<name>/...` on both the Gazebo
and the ROS side, joint states included) and its TF prefix (`<name>/`
in front of every frame and every sensor `frame_id`). A name is letters,
digits and underscores, starting with a letter; the generator refuses
anything else.

The launch argument is the name. `sim.launch.xml` always passes `name:=`,
`x500` by default, to `configure_vehicle.py --name`, which applies it to the
config before generating the artifacts, so the model name, the plugin
topics, the frames and the bridge cannot disagree. A `topic_namespace` in a
custom config is therefore overridden by the launch; it only names the
instance when the generator runs without `--name`. `x`, `y`, `z`, `roll`,
`pitch` and `yaw` place the instance:

```bash
ros2 launch x500_gazebo sim.launch.xml name:=uav_b x:=2 yaw:=1.57
```

Per part `topic`, `gz_topic` and `ros_topic` overrides go under the
instance name too, so two instances of one config never share a topic; an
override that starts with a slash is used as given and is then shared.
`extra_bridge_topics` are appended to the bridge config verbatim, so they
are shared by every instance too.

`sim.launch.xml` starts a Gazebo server of its own, so running it twice
gives two simulations, not two quads. Several instances share one world
through gz-maritime, whose simulation launch names no vehicle and whose
spawn launch adds any vehicle by name and pose, running this generator for
it:

```bash
ros2 launch kai_bringup simulation.launch.xml world:=$(ros2 pkg prefix --share x500_gazebo)/worlds/x500_ground.sdf
```

then, one command per quad:

```bash
x500="$(ros2 pkg prefix x500_gazebo)/lib/x500_gazebo/configure_vehicle.py --config $(ros2 pkg prefix --share x500_description)/config/x500.yaml"
ros2 launch kai_bringup spawn_vehicle.launch.xml name:=uav_a y:=2 z:=0.25 generator:="$x500"
ros2 launch kai_bringup spawn_vehicle.launch.xml name:=uav_b y:=-2 z:=0.25 generator:="$x500"
```

Each quad gets its topics under its name, its own bridge and
`robot_state_publisher` in its namespace and its own TF prefix; the clock
is bridged once by the simulation launch, which drops the `/clock` entry
this bridge config carries. To run several **simulations** side by side
instead, give each Gazebo instance its own `GZ_PARTITION` and each ROS
graph its own `ROS_DOMAIN_ID`.
