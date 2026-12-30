# Wind and current

The wind and the ocean current are each one field on the world, and every vehicle in it meets the same one.

With the `standard` models, the current is uniform and horizontal, and the wind is a mean wind with gusts that travel with it and an optional logarithmic profile with height. Each pushes on a vehicle's marked shapes with quadratic drag on their projected area. The shapes are cut at the flat water level, not at the waves.

The markup, main parameters and topics are in [Wind](../reference/plugins/wind.md) and [Ocean current](../reference/plugins/ocean-current.md), which link to the full list of parameters in the source. The code is in [gz_wind](https://github.com/HonuRobotics/gz-maritime/tree/lyrical/gz_wind) and [gz_ocean_current](https://github.com/HonuRobotics/gz-maritime/tree/lyrical/gz_ocean_current).

## The wind field

The system keeps the wind on the world entity as a recipe, the way the wave
field works, and writes it into gz-sim's wind entity at the world's origin.

## The ocean current field

The current is horizontal and uniform with the `standard` model, and
constant between changes: on the kilometer and hour scales these worlds work at, that is the
water. The system keeps it on the world entity as a recipe, the way the wind
and the wave field work, written as a component change and nothing else, so
every consumer, loaded with the world or spawned later, sees it on the same
step.

## Marked shapes in a current

The marks are a hydrodynamic model of their own, for a vehicle without
identified coefficients: the water's drag on the hull, relative to the
water. A vehicle uses one model, its Hydrodynamics plugin or the marks,
never both. The marks damp more than surge and sway: the plan area damps
heave, drag on the part below the center of mass rolls and pitches the
hull, and a shape off the center line yaws it, so any plugin damping beside
them counts those axes twice. If a marked vehicle needs more yaw damping,
a Hydrodynamics plugin with yaw terms only (`nR`, `nRabsR`) is the most it
may add, and only when no marked shape is off the center line. The drag
acts at the center of each wet part, so a single centered box has no yaw
damping at all; a hull of two pontoons does.

Each face of a shape is cut by how vertical its axis is, so a cylinder
lying along the hull, the way a pontoon is modeled, has half its end cap
wet when half of it is under, and its plan area stays whole. The cut is at
the flat `<water_level>`, not the wave surface, like the windage and the
buoyancy: a hull pitching in waves sees its wet part change with its own
heave and pitch, not with the waves.

## Why these models

Gazebo and VRX already have a wind, and Gazebo has a current. These are the reasons for not using them.

**The wind and the current belong to the world.** VRX's wind is set in the world file, and no other system can ask it what the wind is at a point. Gazebo's current changes at run time through a topic that each vehicle's hydrodynamics listens to: a change arrives a variable number of steps after it is sent, so no two runs agree. A recipe on the world entity changes on one known step, and a sensor, a scoring system or a vehicle spawned later can ask it at any point.

**The load is on marked shapes.** Gazebo's wind pushes on a link in proportion to its mass, about thirty times too hard for a small hull: the custom USV would drift at 1 m/s in a 5 m/s breeze, where 0.07 m/s is right. VRX pushes only on the models its world lists by name. A marked shape is pushed by its own area, on any vehicle, whatever its name, and at its own height, so a mast heels the boat and turns it.

**The gusts repeat, given a seed.** A test of station keeping needs a wind that veers the same way in every run. The gusts are a sum of sinusoids with phases drawn from a seed, on both the speed and the direction. They depend only on the seed, the place and the time, so every system that asks computes the same gust. Set `<seed>` for the same gusts in every run; the default, 0, draws a new seed each run.

**The wind can grow with height.** Over the sea, the wind at the deck of a boat can be well under the wind at 10 m. With a roughness length set, a drone above a boat feels more wind than the boat does.

**The two directions follow their own fields.** The wind is given by where it comes from, as in weather reports and ArduPilot, and the current by where it sets toward, as on charts and in tide tables. Both are in degrees clockwise from north. VRX gives the direction the wind blows toward, counterclockwise from east, so a wind of 240 in VRX is a wind of 30 here.

## Limits

- The wind and the `standard` current are the same everywhere on the water, apart from gusts and height. A current that varies with depth, place or time needs [a model of its own](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_ocean_current/README.md#adding-a-model).
- A change is a step, not a ramp.
- The wind does not change the sea state.
- Thrusters do not feel the current.
- Fins, keels and rudders do not feel it either: Gazebo's LiftDrag system cannot read the world's current.
