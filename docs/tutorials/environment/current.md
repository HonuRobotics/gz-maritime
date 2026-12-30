# Current

Change the ocean current while the simulation runs, and watch a boat drift with it. It starts from [First simulation](../first-simulation.md).

At the end a 0.5 m/s current carries the custom USV east, and Gazebo draws the water and the boat's track.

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

## See the current

In the panel, pick **Trails** under **Show**: the water streams past. Turn the current with the compass, and its trails swing. A current model that varies with place shows its pattern.

Then tick **On the vehicles** to draw:

- the water flowing past the hull at its origin, a solid arrow 1 m above it: the current there, taken at the water level, less the vehicle's velocity over the ground. A boat drifting with the current has none; a moored one, or one holding station, shows the whole current.
- its track over the ground, fading over the last 30 s, and a line along its heading, so a boat crabbing in a current shows its track and its heading apart.

To start a world with a current of your own, see [Before a run: the world file](index.md#before-a-run-the-world-file). How the current is modeled is in [Wind and current](../../explanation/wind-and-current.md).

Next: [Run the scenarios and the demo](index.md#run-the-scenarios-and-the-demo), which change the wind and the current together.
