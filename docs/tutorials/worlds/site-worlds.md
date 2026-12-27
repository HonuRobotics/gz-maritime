# Sail the competition sites

Besides the open water world, gz-maritime ships five real competition venues
and an indoor pool. This tour is for a reader who has driven the custom USV on
open water ([First simulation](../first-simulation.md)) and wants to see it
somewhere else. It puts the boat in Honolulu, changes the sea, moves to Marina
Bay in Singapore, and ends with a Blue Robotics vehicle in the pool.

Every venue, with its start points, water and downloads, is in
[Competition sites and the pool](../../reference/competition-sites.md).

## 1. Start a site

Pass the site to the simulation launch:

```bash
ros2 launch kai_bringup simulation.launch.xml world:=sand_island.sdf
```

```{figure} ../../how-to/images/sand-island.jpg
:alt: Honolulu harbor under trade wind clouds, container cranes along the quay, downtown towers and the Koolau range behind

The Sand Island world at its opening view, across the harbor.
```

First use needs the network. The sites come from Fuel the first
time they load; after that they are cached.

## 2. Spawn a vehicle

Spawn the custom USV at the start point the site recommends:

```bash
ros2 launch kai_bringup spawn_vehicle.launch.xml name:=boat_a x:=60 y:=120 yaw:=-2.76 \
  xacro:=$(ros2 pkg prefix --share kai_custom_vehicle)/models/custom_usv/model.sdf.xacro \
  bridge:=$(ros2 pkg prefix --share kai_custom_vehicle)/config/ros_gz_bridge.yaml.in \
  urdf:=$(ros2 pkg prefix --share kai_custom_vehicle)/urdf/custom_usv.urdf.xacro
```

Any other vehicle spawns the same way, see
[Spawn and drive](../../how-to/own-vehicle/spawn-and-drive.md).

## 3. Change the sea state

```bash
gz service -s /world/default/wave/set_parameters --reqtype gz.msgs.Param \
  --reptype gz.msgs.Boolean --timeout 2000 \
  --req 'params {key: "sea_state" value {type: INT32 int_value: 2}}'
```

A rowing lake never sees more than wind chop, and a
lagoon or a gulf at most a slight sea; higher codes are open sea and look
wrong between shores. Sand Island and La Spezia take any code: it sets the
open sea, and their sheltered water gets a share of it. The call and its
range are in [Services and topics](../../reference/services-and-topics.md#examples).

## 4. Try another site

The custom USV's own launch starts a site and spawns the boat in one go.
Stop the first simulation, then start Marina Bay, with the boat on course A:

```bash
ros2 launch kai_custom_vehicle sim.launch.xml world:=marina_bay.sdf x:=-45 y:=12 yaw:=0.55
```

```{figure} ../../how-to/images/marina-bay.jpg
:alt: The Promontory's lawn in the foreground, the RobotX pontoon reaching into the bay, and Marina Bay Sands with its SkyPark across the water

The Marina Bay world at its opening view, over the Promontory.
```

[RobotX 2026](../../reference/competition-sites.md#robotx-2026) is the same
bay set up as at the challenge.

## 5. Dive in the aquatic center

The last stop needs the simulation stopped again. It is an indoor pool: an Olympic competition pool and a diving
well with a pit.

The water is clear and still, with hard walls and a floor, so it suits what the open
sea makes hard to see: an underwater vehicle's depth hold, a sonar or a DVL
against a known floor, a surface vehicle in a straight lane.

```{figure} ../../how-to/images/aquatic-centre.jpg
:alt: An indoor pool hall: the ten lane competition pool in the foreground with the BlueBoat in it, the diving well and its platform tower beyond, stands along the north side

The aquatic center at its opening view, the BlueBoat in lane 4.
```

The Blue Robotics vehicles ([BlueBoat and BlueROV2](https://honurobotics.github.io/bluerobotics_models/lyrical/index.html))
launch straight into it. The BlueROV2, in the diving well:

```bash
world=$(ros2 pkg prefix --share kai_gazebo)/worlds/aquatic_centre.sdf
ros2 launch bluerov2_gazebo sim.launch.xml world:=$world x:=45 z:=-2.5
```

Or the BlueBoat, in lane 4:

```bash
world=$(ros2 pkg prefix --share kai_gazebo)/worlds/aquatic_centre.sdf
ros2 launch blueboat_gazebo sim.launch.xml world:=$world x:=-20 y:=-1.25
```

The pool's dimensions, depths and other start points are in its
[reference section](../../reference/competition-sites.md#the-aquatic-center).

[Use your own world](../../how-to/own-world.md) explains the contract
the worlds share if you want to build a site of your own.
