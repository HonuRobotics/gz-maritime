# Wind

## Wind markup

What a model says to the wind system.

| Where | Markup | Meaning |
|---|---|---|
| A `<collision>` in a model | `gz:wind="true"` (same `xmlns:gz` root attribute) | The wind pushes on this shape, by the part of it above the water, with quadratic drag on its projected area per axis, taking the wind at the center of that part. `"1"` works too. A mesh counts as its bounding box. A buoyancy box can carry both marks. |
| The same `<collision>` | `gz:wind_cd="1.2"` | Its drag coefficient; the plugin's `<default_drag_coefficient>` otherwise. |
| A `<sensor>` on a link | `type="custom" gz:type="anemometer"` | Reads the apparent wind at the sensor, in the sensor frame, as `gz.msgs.Twist` on its `<topic>`, at its `<update_rate>` (every step without one), with its `<frame_id>`. |


## Wind parameters

The world loads the wind system and sets the wind:

```xml
<plugin filename="gz-maritime-wind-system" name="gz::sim::maritime::Wind">
  <speed>6</speed>
  <direction>270</direction>
</plugin>
```

- `<speed>` and `<direction>` set the mean wind. Without them, the wind starts as the world's `<wind><linear_velocity>`.
- `<speed_gust>` and `<direction_gust>` add gusts.
- `<roughness_length>` gives a wind that grows with height.

Every parameter, with its unit and default, is documented in the source, in [`Wind.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_wind/src/systems/Wind.hh).

A system that needs the wind at a point asks `gz::sim::wind::WindAt`, or
keeps a `gz::sim::wind::WindSampler`, from the `gz_wind` library.


## Changing the wind while the simulation runs

The wind changes while the simulation runs on the topic
`/world/default/wind/set`, a `gz.msgs.Param` with most of the wind's parameters as keys, such as `speed`, `direction` and `speed_gust`, in
any combination.
The simulation launch bridges it from ROS as
`ros_gz_interfaces/msg/ParamVec`, with each key a double parameter. The
current wind is published on `/world/default/wind_info` as `gz.msgs.Wind`,
and on `/world/default/wind/velocity` as `gz.msgs.Twist`, which the
simulation launch bridges to ROS as `geometry_msgs/msg/TwistStamped` in the
`world` frame. Gazebo's rotor, wing and air speed systems all read the same
wind, at the reference height.

### Direction and units

- **Speed** in meters per second, at the reference height, 10 m unless the
  world says otherwise, as in weather reports.
- **Direction** the wind comes from, in degrees clockwise from true north,
  as in weather reports, ArduPilot and the marine textbooks: 0 is a north
  wind, blowing south; 270 is a west wind, blowing east.
- **North** is the world's, from its `<spherical_coordinates>`, the same
  north its GPS and magnetometer use. With the `ENU` orientation and a
  `heading_deg` of 0, which every world in `kai_gazebo` has, north is the world's +y
  axis and east its +x axis.
- **The ground truth** on `/world/default/wind_info` is the air's velocity
  in the world frame, not a direction: a west wind of 6 m/s reads
  `x: 6, y: 0` in these worlds.

A 6 m/s wind from the west, from ROS:

```bash
ros2 topic pub --once /world/default/wind/set ros_gz_interfaces/msg/ParamVec \
  "{params: [{name: speed, value: {type: 3, double_value: 6.0}}, {name: direction, value: {type: 3, double_value: 270.0}}]}"
```

Gusts of 1.5 m/s that last about 3 s, from ROS:

```bash
ros2 topic pub --once /world/default/wind/set ros_gz_interfaces/msg/ParamVec \
  "{params: [{name: speed_gust, value: {type: 3, double_value: 1.5}}, {name: speed_gust_time, value: {type: 3, double_value: 3.0}}]}"
```

From Gazebo, turning it to come from the south, and reading it back:

```bash
gz topic -t /world/default/wind/set -m gz.msgs.Param \
  -p 'params {key: "direction" value {type: DOUBLE double_value: 180}}'
gz topic -e -t /world/default/wind_info -n 1
```
