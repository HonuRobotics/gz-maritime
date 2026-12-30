# Ocean current

## Ocean current markup

What a model says to the ocean current system.

| Where | Markup | Meaning |
|---|---|---|
| A `<collision>` in a model | `gz:ocean_current="true"` (same `xmlns:gz` root attribute) | The water pushes on this shape, by the part of it below the water, with quadratic drag on its projected area per axis, taking the current at the centre of that part and the shape's own velocity there. `"1"` works too. A mesh counts as its bounding box. A buoyancy box can carry the buoyancy and wind marks too. |
| The same `<collision>` | `gz:ocean_current_cd="1.2"` | Its drag coefficient; the plugin's `<default_drag_coefficient>` otherwise. |

The marks are a hydrodynamic model of their own, for a vehicle without
identified coefficients: the water's drag on the hull, relative to the
water. A vehicle uses one model, its Hydrodynamics plugin or the marks,
never both. The marks damp more than surge and sway: the plan area damps
heave, drag on the part below the centre of mass rolls and pitches the
hull, and a shape off the centre line yaws it, so any plugin damping beside
them counts those axes twice. If a marked vehicle needs more yaw damping,
a Hydrodynamics plugin with yaw terms only (`nR`, `nRabsR`) is the most it
may add, and only when no marked shape is off the centre line. The drag
acts at the centre of each wet part, so a single centred box has no yaw
damping at all; a hull of two pontoons does.

Each face of a shape is cut by how vertical its axis is, so a cylinder
lying along the hull, the way a pontoon is modelled, has half its end cap
wet when half of it is under, and its plan area stays whole. The cut is at
the flat `<water_level>`, not the wave surface, like the windage and the
buoyancy: a hull pitching in waves sees its wet part change with its own
heave and pitch, not with the waves.


## Ocean current parameters

What a world says to the ocean current system.

| Markup | Meaning |
|---|---|
| `<speed>`, `<direction>` | The current: m/s, and the direction it sets towards in degrees clockwise from north (90, setting east, flows towards +x). The opposite convention from the wind, which is given by where it comes from. Also keys on the ocean current topic, below. |
| `<model>` | The current model the recipe names, `standard` by default: uniform and horizontal. A new model is one class registered under a name; nothing else changes. |
| `<water_level>` | World z of the water's surface, 0 by default: where the load on marked shapes cuts them, and where a model that varies with depth puts the surface; `standard` does not read it. |
| `<parameters>` | The parameters a model owns, one element each, such as `<source>`, the file of a gridded current. Opaque to the system, which only stores and replicates them; the model accepts or refuses them. A leaf is its text; an element with children or attributes of its own, such as `<layer><depth>10</depth></layer>`, is its SDF text, for the model to parse. A name that repeats is a list, numbered in order: three `<constituent>` elements are `constituent.0`, `constituent.1` and `constituent.2`. `standard` takes none. |
| `<seed>` | For a model that draws random numbers; `standard` draws none. 1 by default, so a run repeats; 0 draws a new one each run. |
| `<publish_rate>` | Rate of the ground truth, 10 Hz by default. |
| `<water_density>`, `<default_drag_coefficient>` | For the load on marked shapes: 1025 kg/m³ and a drag coefficient of 1 by default. The load cuts each shape at `<water_level>`. |

Any other element is warned about and ignored, so a typo such as `<speeed>`
does not leave slack water in silence. A `<model>` nobody registered, or one
that refuses its parameters, is one error from the system, and the world has
no current and no ground truth.

The current is horizontal and uniform with the `standard` model, and
constant between changes: on the kilometre and hour scales these worlds work at, that is the
water. The system keeps it on the world entity as a recipe, the way the wind
and the wave field work, written as a component change and nothing else, so
every consumer, loaded with the world or spawned later, sees it on the same
step. A system that asks the current every step keeps a
`gz::sim::ocean_current::OceanCurrentSampler`, from the `gz_ocean_current`
library; `gz::sim::ocean_current::OceanCurrentAt` builds the model on every
call and suits an occasional query. The query is a point query: a consumer that spans a gradient
integrates over its own extent with repeated queries.


## Changing the current while the simulation runs

The ocean current is set in the world file and changes while the simulation
runs on the topic `/world/default/ocean_current/set`: a `gz.msgs.Param` with
`speed` (m/s), `direction` (degrees the current sets towards, clockwise
from north, kept in [0, 360)) or `water_level` (m), in any combination, each
a double or an integer; any other key is a parameter the model owns and takes
a string or a number. The simulation launch bridges it from ROS as
`ros_gz_interfaces/msg/ParamVec`. A message is applied whole or not at all:
one key out of range, of the wrong type, or refused by the model, and it
changes nothing. The model itself cannot change at run time: a `model` key
is refused. A change takes effect on the next step, for every vehicle
at once. The current is published on `/world/default/ocean_current_info` as
`gz.msgs.Twist`, which the simulation launch bridges to ROS as
`geometry_msgs/msg/TwistStamped` in the `world` frame.

### Direction and units

- **Speed** in metres per second.
- **Direction** the current sets towards, in degrees clockwise from true
  north, as charts draw it and tide tables predict it: 0 sets north, 90 sets
  east. The wind is given the other way round, by where it comes from: a
  wind from 270 and a current setting 090 move a boat the same way.
- **North** is the world's, the same one the wind and the GPS use: with the
  `ENU` orientation and a `heading_deg` of 0, which every world here has,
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
