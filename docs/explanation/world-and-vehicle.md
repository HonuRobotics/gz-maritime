# The world and the vehicle

## What a world provides, what a vehicle brings

A vehicle is spawned into a world it has never seen, under a name, and
works because each side keeps to a short contract.

The world provides, and every world shipped here does
([Use your own world](../how-to/own-world.md)):

- the physics, user commands and scene broadcaster systems;
- the sensor systems: IMU, magnetometer, NavSat, air pressure and rendered
  sensors, with `<spherical_coordinates>` for the GPS and the magnetic
  field;
- the gz-maritime buoyancy system, reading marked collisions and naming
  nobody, with the waterline at z = 0;
- a wave source and the drawn sea, and somewhere solid for a vehicle that
  does not float, like the landing pad.

The vehicle brings, for one instance name
([Spawn and drive](../how-to/own-vehicle/spawn-and-drive.md#what-the-launch-needs-from-a-vehicle)):

- a model whose name, plugin topics and sensor frames all carry the
  instance name, with its displacement collisions marked
  `gz:buoyancy="true"`;
- a bridge configuration for those topics, without a clock entry, and a
  URDF for `robot_state_publisher`, when it has them;
- either a model xacro that takes `name:=`, or a generator that writes the
  three files for `--name` and `--out-dir`.

## Why the URDF comes first

ROS tools (RViz, `robot_state_publisher`, navigation and manipulation stacks)
read URDF, and Gazebo can read it too. With one URDF describing the vehicle,
the robot you see in RViz and the one Gazebo simulates can't drift apart.
Everything that only matters to the simulator (the displacement volume,
plugins, sensors) lives in the separate simulation model. The custom USV
keeps both files in one package; the Blue Robotics and Holybro vehicles
split them into a description package and a Gazebo package. Either way the
URDF stays on its own.

### What survives the conversion

Gazebo converts the URDF when it loads it, and in doing so **merges every
link attached by a fixed joint into its parent**. On the custom USV,
`imu_link` and `gps_link` stop being links, but survive as **frames** with the
same names. That has two consequences:

- A plugin that needs a *link* must name one that survives: here `base_link`
  or a propeller.
- A sensor can still be placed at `imu_link`, because poses can be given
  relative to a frame.

## Floating vehicles the world doesn't know

**The problem.** Gazebo's buoyancy system floats the links named in the
world file's `<enable>` list, or, with no list, every collision of every
model. A world shared by many vehicles, some spawned while it runs, can't
know their names in advance; and floating everything is wrong, because a
vehicle's contact geometry (brackets, hatches, thruster housings) is rarely
what displaces its water.

**The options considered:**

| Option | Why it was not chosen |
|---|---|
| List every vehicle's links in the world | The world has to know every vehicle before it starts, and a vehicle spawned later, or a second copy of one, never floats. |
| No list at all | Everything floats, contact geometry included. |
| Generate the world from a template at launch, filling in `<enable>` | The world still needs every vehicle's link names, and every custom world needs the same template machinery. |
| Enable and disable services on the world plugin, with a model plugin that calls them | Works, but needs transport, retries until the service exists, and a re-scan of links that already exist. Two plugins where one will do. |
| A second, model-scoped instance of the plugin reading the world's fluid | Works, but two instances can push the same link twice, and every plugin loop has to be scoped to its model. |
| **Mark the collisions that displace** | Chosen. |

**The chosen design.** A collision carries an attribute, `gz:buoyancy="true"`,
and a link with any marked collision floats by those alone, whatever the
model is called. Its other collisions stay contact geometry. The world adds `<enable_by_default>false</enable_by_default>`
so that unmarked collisions never float, and names nobody.

```{mermaid}
flowchart LR
  M["model.sdf<br/><i>collision gz:buoyancy=&quot;true&quot;</i>"]
  S["ros_gz_sim create<br/><i>any name</i>"]
  B["Buoyancy system<br/><i>enable_by_default false</i>"]
  M --> S --> B
  B -->|floats| L["the marked collisions only"]
```

Why it is the simplest of the six:

- **Plain SDF.** The mark is data in the model file. No service, no second
  plugin, no timing, no name lookup.
- **Contact and displacement are separate shapes.** A bracket keeps its
  contact box and adds no buoyancy; a hull gets both. The hulls you bump with
  and the volume that floats you are different shapes, even when they
  coincide, so a bracket or a sensor housing never adds buoyancy by accident.
- **Renaming and copies are free**, because nothing refers to a name.
- **Nothing changes for existing worlds.** With neither tag the plugin
  behaves as it always has.

**Where it lives.** The change is upstream in Gazebo,
[gz-sim commit 229ec07e](https://github.com/gazebosim/gz-sim/commit/229ec07e673b6317fec57af50fd652bcd9bde0ed).
Until a Gazebo release with it reaches the ROS vendor packages,
gz-maritime's `gz_buoyancy` package carries the plugin with that change
applied, plus a workaround for a gz-math bug that crashed the simulation
when a box hull floated almost level
([gazebosim/gz-math#847](https://github.com/gazebosim/gz-math/pull/847)).
When the release arrives, worlds switch the plugin name back to
`gz-sim-buoyancy-system` and no vehicle changes.


## One name per instance

Several vehicles in one simulation need separate topics, ROS names and TF
trees. The [multi-vehicle plan](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/MULTI_VEHICLE_PLAN.md)
lays the rules out; `kai_bringup` and the custom USV follow them:

- the **simulation part** of a launch (server, GUI, `/clock`) is separate
  from the **spawn part** (one instance: model, bridge, state publisher),
  so the first runs once and the second once per vehicle;
- the spawn part is **one generic launch**, `spawn_vehicle.launch.xml`, that
  renders a vehicle's model xacro, bridge template and URDF for a name, or
  runs the vehicle's own generator; a vehicle ships files, not launch
  machinery, and a second copy of it is the same command with another name;
- one **name** per instance drives the model name, every topic, the ROS
  namespace and `robot_state_publisher`'s `frame_prefix`; the URDF carries
  no name, so one description serves every instance;
- a vehicle's bridge carries **no `/clock`**; the simulation part bridges it
  once.

Everything about an instance follows its `name`:

| | `name:=boat_a` gives |
|---|---|
| Gazebo model | `boat_a` |
| Gazebo and ROS topics | `/boat_a/motor_port/cmd`, `/boat_a/imu`, ... |
| ROS namespace | `/boat_a/ros_gz_bridge`, `/boat_a/robot_state_publisher` |
| TF frames | `boat_a/base_link`, `boat_a/imu_link`, ... |
| Sensor `frame_id` | `boat_a/imu_link` |
| RViz | fixed frame `boat_a/base_link`, RobotModel TF Prefix `boat_a`, description on `/boat_a/robot_description` |

The model file carries the name in its topics and frame ids (the xacro
`name` argument), the launch puts the nodes in the namespace,
`robot_state_publisher`'s `frame_prefix` puts it on the TF frames, and
`rviz.launch.xml` writes an RViz config that looks the robot up under it.
The URDF itself never contains it. A name must work as all four at once:
letters, digits and underscores, starting with a letter.

## One thruster interface

Every vehicle here drives its propellers through `gz_thruster`, Gazebo's
thruster system with a **normalized command** mode: a command in [-1, 1]
is scaled onto the plugin's thrust limits, 1 to `max_thrust_cmd` and -1 to
`min_thrust_cmd`. Thrust in newtons is not something a real driver can
honour, since it depends on battery voltage and propeller state; an
autopilot or a controller produces a normalized output and the ESC maps it
onto the motor. With one interface, a controller written against the custom
USV drives the BlueBoat unchanged, and an autopilot's servo outputs map onto
it directly. The mode is on its way upstream; when a Gazebo release carries
it, vehicles switch the plugin's filename and name and nothing else.

## Hydrodynamic damping

The plugin is `gz-maritime-hydrodynamics-system`, from `gz_hydrodynamics`:
Gazebo's Hydrodynamics with a few changes. The main one: it damps against the
water rather than the ground, so the boat drifts with the world's ocean
current. gz-sim's
own `gz-sim-hydrodynamics-system` takes the same coefficients but doesn't see
the world's current, so a boat that names it sits still in one.

By default the plugin takes the hull's velocity and applies the drag at the
origin of its link. When the thrust acts on another line, say below
`base_link`, thrust and drag make a couple and the vehicle pitches or rolls
under way. The coefficients are only valid about the point they were defined
at, so name that point, the **centre of pressure**, in the link frame: where
the coefficients were identified or, for coefficients without coupling terms,
where the drag acts on the hull. The plugin then takes the velocity and the
current there and applies the drag there.

### Added mass

When a hull speeds up it also drags some water along, which makes it feel
heavier than it is. Gazebo models this with `<fluid_added_mass>` inside a
link's `<inertial>`. A URDF can't express that element, and a merged include
can't add it to a link that comes from the URDF. For a small, slow boat it is
safe to leave out.
