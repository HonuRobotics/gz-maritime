# Current

Change the ocean current while the simulation runs, and watch a boat drift with it. It starts from [First simulation](../first-simulation.md).

At the end a 0.5 m/s current carries the custom USV east while a second one stays at its mooring, and Gazebo draws the water and both boats' tracks.

## Start the simulation

```bash
ros2 launch kai_custom_vehicle sim.launch.xml
```

The custom USV floats in the open water world, on slack water, and with the Ocean current panel on the right.

## Set the current

In the Ocean current panel, set the speed to 0.5 and the direction to 90, and press **Apply**. The speed is in m/s, and the direction is the one the current **sets toward**, in degrees clockwise from north, so 90 flows east. The panel also has the water level (m).

The same change from ROS 2, in a second terminal:

```bash
ros2 topic pub --once /world/default/ocean_current/set ros_gz_interfaces/msg/ParamVec \
  "{params: [{name: speed, value: {type: 3, double_value: 0.5}}, {name: direction, value: {type: 3, double_value: 90.0}}]}"
```

Read back the current the world has now:

```bash
gz topic -e -t /world/default/ocean_current_info -n 1
```

It is the water's velocity, not a direction: `x: 0.5`, with `y` close to 0, is 0.5 m/s toward the east.

The wind is given the other way around: a wind from 270 and a current setting 090 both go east.

## Watch the boat drift

```bash
gz model -m custom_usv -p
```

Run it twice, 10 s apart: the boat has moved about 5 m along `x`. With its propellers stopped, it drifts at the speed of the water.

## Moor a second boat

Spawn another custom USV with a mooring, a ball joint to the world 2 m ahead of its origin:

```bash
xacro $(ros2 pkg prefix --share kai_custom_vehicle)/models/custom_usv/model.sdf.xacro name:=moored_usv \
  | sed 's|</model>|<joint name="mooring" type="ball"><pose>2 0 0 0 0 0</pose><parent>world</parent><child>base_link</child></joint></model>|' \
  > /tmp/moored_usv.sdf
ros2 run ros_gz_sim create -name moored_usv -file /tmp/moored_usv.sdf -y 4 -Y 3.14
```

It appears 4 m north of where the first boat started, with its bow into the current. The joint acts as a rigid mooring line: the boat can swing around that point, but not leave it. It is spawned without a ROS bridge, so it has no ROS topics.

```bash
gz model -m moored_usv -p
```

Run it twice, 10 s apart, as for the first boat: this one stays at `x` 0, `y` 4.

## See the current

In the panel, pick **Trails** under **Show**: the water streams past. Turn the current with the compass, and its trails swing; the moored boat swings around its mooring until its bow points into the current again. A current model that varies with place shows its pattern.

Then tick **On the vehicles** to draw:

- the water flowing past the hull at its origin, a solid arrow 1 m above it: the current there, taken at the water level, less the vehicle's velocity over the ground. The drifting boat has none. The moored one shows the whole current, a 2 m arrow at 0.5 m/s, as would a boat holding station.
- its track over the ground, fading over the last 30 s, and a line along its heading, so a boat crabbing in a current shows its track and its heading apart. The drifting boat trails a 15 m track; the moored one has only its heading line, until it swings.

To start a world with a current of your own, see [Before a run: the world file](index.md#before-a-run-the-world-file). How the current is modeled is in [Wind and current](../../explanation/wind-and-current.md).

Next: [Run the scenarios and the demo](index.md#run-the-scenarios-and-the-demo), which change the wind and the current together.
