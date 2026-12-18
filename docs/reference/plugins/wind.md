# Wind

## Wind markup

What a model says to the wind system.

| Where | Markup | Meaning |
|---|---|---|
| A `<collision>` in a model | `gz:wind="true"` (same `xmlns:gz` root attribute) | The wind pushes on this shape, by the part of it above the water, with quadratic drag on its projected area per axis, taking the wind at the centre of that part. `"1"` works too. A mesh counts as its bounding box. A buoyancy box can carry both marks. |
| The same `<collision>` | `gz:wind_cd="1.2"` | Its drag coefficient; the plugin's `<default_drag_coefficient>` otherwise. |
| A `<sensor>` on a link | `type="custom" gz:type="anemometer"` | Reads the apparent wind at the sensor, in the sensor frame, as `gz.msgs.Twist` on its `<topic>`, at its `<update_rate>` (every step without one), with its `<frame_id>`. |


## Wind parameters

What a world says to the wind system. Each parameter but `<model>`,
`<publish_rate>`, `<air_density>` and `<default_drag_coefficient>` is also a
key on the wind topic, below.

| Markup | Meaning |
|---|---|
| `<speed>`, `<direction>` | The wind: m/s, and the direction it comes from in degrees clockwise from north (270, from the west, blows towards +x). |
| `<vertical>` | The vertical wind, m/s, positive up; the z of the world's `<wind>` by default. |
| `<wind><linear_velocity>x y z</linear_velocity></wind>` on the world | Used as the starting wind when the plugin sets neither `<speed>` nor `<direction>`. |
| `<speed_gust>`, `<speed_gust_time>`, `<direction_gust>`, `<direction_gust_time>` | Gusts: standard deviation (m/s, degrees) and correlation time (s, 2 and 10 by default) of the speed and the direction; 0 is steady. The gusts travel with the mean wind. |
| `<reference_height>`, `<roughness_length>`, `<water_level>` | The height above the water `<speed>` is given at, 10 m by default, the surface roughness of a logarithmic wind profile, 0.0002 m over open sea (0, the default, is a uniform wind; it slows the mean wind, not the gusts), and the world z of the water. Gazebo's rotor and wing systems see the reference height wind. |
| `<model>` | The wind model the recipe names, `standard` by default. |
| `<seed>` | Seed of the gusts; the same seed repeats them, and 0, the default, draws one each run. |
| `<publish_rate>` | Rate of the ground truth, 10 Hz by default. |
| `<air_density>`, `<default_drag_coefficient>` | For the windage: 1.225 kg/m³ and 1 by default. |

The system keeps the wind on the world entity as a recipe, the way the wave
field works, and writes it into gz-sim's wind entity at the world's origin.
A system that needs the wind at a point asks `gz::sim::wind::WindAt`, or
keeps a `gz::sim::wind::WindSampler`, from the `gz_wind` library.


## Changing the wind while the simulation runs

The wind changes while the simulation runs on the topic
`/world/default/wind/set`: a `gz.msgs.Param` with `speed` (m/s),
`direction` (degrees the wind comes from, clockwise from north, kept in
[0, 360)), `vertical` (m/s, positive up), or any of the gust parameters, in
any combination.
The simulation launch bridges it from ROS as
`ros_gz_interfaces/msg/ParamVec`, with each key a double parameter. The
current wind is published on `/world/default/wind_info` as `gz.msgs.Wind`,
and on `/world/default/wind/velocity` as `gz.msgs.Twist`, which the
simulation launch bridges to ROS as `geometry_msgs/msg/TwistStamped` in the
`world` frame. Gazebo's rotor, wing and air speed systems all read the same
wind, at the reference height.

### Direction and units

- **Speed** in metres per second, at the reference height, 10 m unless the
  world says otherwise, as in weather reports.
- **Direction** the wind comes from, in degrees clockwise from true north,
  as in weather reports, ArduPilot and the marine textbooks: 0 is a north
  wind, blowing south; 270 is a west wind, blowing east.
- **North** is the world's, from its `<spherical_coordinates>`, the same
  north its GPS and magnetometer use. With the `ENU` orientation and a
  `heading_deg` of 0, which every world here has, north is the world's +y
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
