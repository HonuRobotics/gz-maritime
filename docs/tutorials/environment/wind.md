# Wind

Change the wind while the simulation runs, and read what the boat feels. It starts from [First simulation](../first-simulation.md).

At the end a 10 m/s wind from the west blows over the custom USV, Gazebo draws it, and the boat's anemometer reads it.

## Start the simulation

```bash
ros2 launch kai_custom_vehicle sim.launch.xml
```

The custom USV floats in the open water world, with no wind, and with the Wind panel on the right.

## Set the wind

In the Wind panel, set the speed to 10 and the direction to 270, and press **Apply**. The speed is in m/s at the wind's reference height, 10 m above the water, and the direction is the one the wind **comes from**, in degrees clockwise from north, so 270 blows east.

The same change from ROS 2, in a second terminal:

```bash
ros2 topic pub --once /world/default/wind/set ros_gz_interfaces/msg/ParamVec \
  "{params: [{name: speed, value: {type: 3, double_value: 10.0}}, {name: direction, value: {type: 3, double_value: 270.0}}]}"
```

Read back the wind the world has now:

```bash
gz topic -e -t /world/default/wind_info -n 1
```

It is the air's velocity, not a direction: `x: 10`, with `y` close to 0, is 10 m/s toward the east.

## See the wind

In the panel, pick **Trails** under **Show**: the wind streams across the water. Then tick **On the vehicles** to draw the apparent wind, a solid arrow 2 m above the boat: the wind there less the vehicle's velocity, the wind a sailor on board would feel.

The panel also flies a striped wind sock at each `<wind_sock>` the world
places (the open water world has one on the landing pad). A sock points
where the wind goes and droops in light air: down by 80° in calm, straight
out from 7.7 m/s (15 knots) up, and swinging with the gusts, sampled where
it flies. **Wind socks** in the panel turns them off.

## Read the anemometer

```bash
ros2 topic echo --once /custom_usv/anemometer
```

The boat's anemometer reads about 7 m/s along `x`, not 10: over the sea the wind falls off toward the water, and the sensor is well below the reference height.

The wind pushes on the boat too, but slowly. The part of its hulls above the water is small, and after 30 s it drifts east at about 0.03 m/s.

## Add gusts

The panel also has the gusts: the standard deviation of the speed (m/s) and of the direction (degrees), and their correlation times (s). From ROS 2, gusts of 1.5 m/s that last about 3 s:

```bash
ros2 topic pub --once /world/default/wind/set ros_gz_interfaces/msg/ParamVec \
  "{params: [{name: speed_gust, value: {type: 3, double_value: 1.5}}, {name: speed_gust_time, value: {type: 3, double_value: 3.0}}]}"
```

Gusts sweep through the trails, and the wind sock swings with them.

To start a world with a wind of your own, see [Before a run: the world file](index.md#before-a-run-the-world-file). How the wind is modeled is in [Wind and current](../../explanation/wind-and-current.md).

Next: [Current](current.md).
