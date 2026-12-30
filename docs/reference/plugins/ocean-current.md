# Ocean current

## Ocean current markup

What a model says to the ocean current system.

| Where | Markup | Meaning |
|---|---|---|
| A `<collision>` in a model | `gz:ocean_current="true"` (same `xmlns:gz` root attribute) | The water pushes on this shape, by the part of it below the water, with quadratic drag on its projected area per axis, taking the current at the center of that part and the shape's own velocity there. `"1"` works too. A mesh counts as its bounding box. A buoyancy box can carry the buoyancy and wind marks too. |
| The same `<collision>` | `gz:ocean_current_cd="1.2"` | Its drag coefficient; the plugin's `<default_drag_coefficient>` otherwise. |

How the marks relate to a Hydrodynamics plugin, and how a shape is cut at the water, is in [Wind and current](../../explanation/wind-and-current.md#marked-shapes-in-a-current).


## Ocean current parameters

The world loads the ocean current system and sets the current:

```xml
<plugin filename="gz-maritime-ocean-current-system"
        name="gz::sim::maritime::OceanCurrent">
  <speed>0.5</speed>
  <direction>90</direction>
</plugin>
```

- `<speed>` and `<direction>` set the current. The direction is the one it sets toward, the opposite convention from the wind, which is given by where it comes from.
- `<water_level>` is where the load on marked shapes cuts them.
- `<model>` names the current model. The built-in `standard` is uniform and horizontal.
- `<parameters>` holds the parameters a model of your own needs, such as the file of a gridded current. `standard` takes none.

Every parameter, with its unit and default, is documented in the source, in [`OceanCurrent.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_ocean_current/src/systems/OceanCurrent.hh).

Any other element is warned about and ignored, so a typo such as `<speeed>`
does not leave slack water in silence. A `<model>` nobody registered, or one
that refuses its parameters, is one error from the system, and the world has
no current and no ground truth.

A system that asks the current every step keeps a
`gz::sim::ocean_current::OceanCurrentSampler`, from the `gz_ocean_current`
library; `gz::sim::ocean_current::OceanCurrentAt` builds the model on every
call and suits an occasional query. The query is a point query: a consumer that spans a gradient
integrates over its own extent with repeated queries.


## Changing the current while the simulation runs

The ocean current is set in the world file and changes while the simulation
runs on the topic `/world/default/ocean_current/set`, a `gz.msgs.Param` with
parameters as keys, such as `speed` and `direction`, in any combination.
The simulation launch bridges it from ROS as
`ros_gz_interfaces/msg/ParamVec`. A message is applied whole or not at all:
one key out of range, of the wrong type, or refused by the model, and it
changes nothing. The model itself cannot change at run time: a `model` key
is refused. A change takes effect on the next step, for every vehicle
at once. The current is published on `/world/default/ocean_current_info` as
`gz.msgs.Twist`, which the simulation launch bridges to ROS as
`geometry_msgs/msg/TwistStamped` in the `world` frame.

### Direction and units

- **Speed** in meters per second.
- **Direction** the current sets toward, in degrees clockwise from true
  north, as charts draw it and tide tables predict it: 0 sets north, 90 sets
  east. The wind is given the other way around, by where it comes from: a
  wind from 270 and a current setting 090 move a boat the same way.
- **North** is the world's, the same one the wind and the GPS use: with the
  `ENU` orientation and a `heading_deg` of 0, which every world in `kai_gazebo` has,
  north is the world's +y axis and east its +x axis.
- **The ground truth** on `/world/default/ocean_current_info` is the water's
  velocity in the world frame, not a direction: a 0.5 m/s current setting
  east reads `x: 0.5, y: 0` in these worlds.

A 0.5 m/s current setting east, from ROS:

```bash
ros2 topic pub --once /world/default/ocean_current/set ros_gz_interfaces/msg/ParamVec \
  "{params: [{name: speed, value: {type: 3, double_value: 0.5}}, {name: direction, value: {type: 3, double_value: 90.0}}]}"
```

From Gazebo, turning it to set south, and reading it back:

```bash
gz topic -t /world/default/ocean_current/set -m gz.msgs.Param \
  -p 'params {key: "direction" value {type: DOUBLE double_value: 180}}'
gz topic -e -t /world/default/ocean_current_info -n 1
```
