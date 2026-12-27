# Run several instances

Run several copies of a vehicle in one world, or several simulations side by
side. Copies in one world need a name each; simulations need a partition and a
domain each. To try it first with the shipped demo, see
[Several vehicles on one ocean](../tutorials/worlds/several-vehicles.md).

| Vehicle | Default name | Launch | Generator |
|---|---|---|---|
| BlueBoat | `blueboat` | `blueboat_gazebo sim.launch.xml` | `configure_vehicle.py` of `blueboat_gazebo` |
| BlueROV2 | `bluerov2` | `bluerov2_gazebo sim.launch.xml` | `configure_vehicle.py` of `bluerov2_gazebo` |
| X500 | `x500` | `x500_gazebo sim.launch.xml` | `configure_vehicle.py` of `x500_gazebo` |

## Names and overrides

Every instance of a vehicle goes by one name, which is at once its Gazebo
model name, its topic namespace (`/<name>/...` for every sensor and
thruster topic, on both the Gazebo and the ROS side, joint states included)
and its TF prefix (`<name>/` in front of every frame and every sensor
`frame_id`), so two instances have separate TF trees. A name is letters,
digits and underscores, starting with a letter, because it also has to be a
valid ROS name; the generator refuses anything else.
[One name per instance](../explanation/world-and-vehicle.md#one-name-per-instance)
explains the design.

The launch argument is the name. `sim.launch.xml` always passes `name:=`,
the default name above unless you give one, to `configure_vehicle.py --name`, which
applies it to the config before generating the artifacts (the config
actually used is written next to them as `vehicle.yaml`), so the model
name, the plugin topics, the frames and the bridge cannot disagree. A `topic_namespace`
in a custom config is therefore overridden by the launch; it only names the
instance when the generator runs without `--name`. `x`, `y`, `z`, `roll`,
`pitch` and `yaw` place the instance:

```bash
ros2 launch blueboat_gazebo sim.launch.xml name:=boat_b x:=4 yaw:=1.57
ros2 launch x500_gazebo sim.launch.xml name:=uav_b x:=2 yaw:=1.57
```

The node names of bluerobotics_models' own launch
(`robot_state_publisher`, `ros_gz_bridge`) carry no instance name, since
that launch runs one vehicle; gz-maritime's spawn launch, below, runs each
instance's nodes in its namespace.

### Topic overrides under the name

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

## A second instance in the same world

`sim.launch.xml` starts a Gazebo server of its own, so running it twice gives
two simulations, not two vehicles. Several instances share one world through
gz-maritime, whose simulation launch names no vehicle and whose spawn launch
adds any vehicle by name and pose, running the vehicle's generator for it.

Two BlueBoats. In one terminal, the ocean:

```bash
ros2 launch kai_bringup simulation.launch.xml
```

In another terminal, one command per boat:

```bash
boat="$(ros2 pkg prefix blueboat_gazebo)/lib/blueboat_gazebo/configure_vehicle.py --config $(ros2 pkg prefix --share blueboat_description)/config/blueboat.yaml"
ros2 launch kai_bringup spawn_vehicle.launch.xml name:=boat_a y:=4 generator:="$boat"
ros2 launch kai_bringup spawn_vehicle.launch.xml name:=boat_b y:=-4 yaw:=1.57 generator:="$boat"
```

Two X500s. In one terminal, the ground world:

```bash
ros2 launch kai_bringup simulation.launch.xml world:=$(ros2 pkg prefix --share x500_gazebo)/worlds/x500_ground.sdf
```

In another terminal, one command per quad:

```bash
x500="$(ros2 pkg prefix x500_gazebo)/lib/x500_gazebo/configure_vehicle.py --config $(ros2 pkg prefix --share x500_description)/config/x500.yaml"
ros2 launch kai_bringup spawn_vehicle.launch.xml name:=uav_a y:=2 z:=0.25 generator:="$x500"
ros2 launch kai_bringup spawn_vehicle.launch.xml name:=uav_b y:=-2 z:=0.25 generator:="$x500"
```

Each instance gets its topics under its name, its own bridge and
`robot_state_publisher` in its namespace, and its own TF prefix; the clock
is bridged once by the simulation launch, which drops the `/clock` entry
the vehicle's bridge config carries.

The spawn launch loads its nodes into the
simulation launch's container. Run both with the same `use_composition`,
or a spawn waits for a container that never comes.

A controller binds to one instance through its topics. For the Blue Robotics
vehicles, the [teleop stack](https://honurobotics.github.io/bluerobotics_models/lyrical/how-to/teleop.html#a-named-instance-or-two) takes
`name:=boat_b` and runs under `/boat_b`, so a second stack on a second
gamepad drives `boat_a` alongside it.

The boats float on gz-maritime's ocean under any name because
their displacement collisions are marked ([Buoyancy](https://honurobotics.github.io/bluerobotics_models/lyrical/design/buoyancy.html)).
In bluerobotics_models' flat-water worlds, buoyancy is enabled by model name
(`<enable>blueboat::hull_displacement</enable>`), so a renamed instance
needs its own `<enable>` line in a copy of the world. `blueboat_waves.sdf`
floats the marked collisions of any model, so there any name floats.

## Several simulations

To run several simulations side by side, give each Gazebo
instance its own `GZ_PARTITION` and each ROS graph its own `ROS_DOMAIN_ID`.
