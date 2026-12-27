# Wind and current

The markup, parameters and topics are in [Wind](../reference/plugins/wind.md) and [Ocean current](../reference/plugins/ocean-current.md).

## The wind field

The system keeps the wind on the world entity as a recipe, the way the wave
field works, and writes it into gz-sim's wind entity at the world's origin.

## The ocean current field

The current is horizontal and uniform with the `standard` model, and
constant between changes: on the kilometre and hour scales these worlds work at, that is the
water. The system keeps it on the world entity as a recipe, the way the wind
and the wave field work, written as a component change and nothing else, so
every consumer, loaded with the world or spawned later, sees it on the same
step.

## Marked shapes in a current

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
