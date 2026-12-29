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
