# Hydrodynamics

Water resists motion. The Hydrodynamics plugin applies that resistance to one
link of the vehicle as damping: for each direction of motion, one coefficient
that grows with speed and one that grows with speed squared.
[Hydrodynamics](../reference/plugins/hydrodynamics.md) in the Reference lists the coefficients, and
[Hydrodynamic damping](../how-to/own-vehicle/gazebo-composition.md#hydrodynamic-damping)
adds them to a vehicle.

The force is the damping term of Fossen's model of a marine craft, per axis and in the link's frame:

```
F = D(ν_r) · ν_r,    for surge: X = xU · u_r + xUabsU · |u_r| · u_r
```

where ν_r is the velocity relative to the water, and the coefficients are negative.

The damping does not stop at the surface: it acts in the air too. The
coefficients are the vehicle's own, and the custom USV's are placeholders, not
measured.

## Damping against the water

The plugin is `gz-maritime-hydrodynamics-system`, from `gz_hydrodynamics`:
Gazebo's Hydrodynamics with a few changes. The main one: it damps against the
water rather than the ground, so the boat drifts with the world's ocean
current. The current comes from the
world and not from a topic, for the reasons in [Why these models](wind-and-current.md#why-these-models). gz-sim's own
`gz-sim-hydrodynamics-system` takes the same coefficients but doesn't see
the world's current, so a boat that names it sits still in one.

In a world where the [buoyancy follows the waves](buoyancy.md#buoyancy-that-follows-the-waves), the water's velocity includes that of the waves, so the damping also pushes the vehicle with them.

With linear damping, a drifting boat settles at the current's speed quickly. With quadratic damping alone it only
approaches it: a boat the size of the custom USV is still about 6 % short after a minute. A test of the drift has
to allow for that.

[PROVENANCE.md](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_hydrodynamics/PROVENANCE.md)
lists every change.

## Where the drag acts

By default the plugin takes the hull's velocity and applies the drag at the
origin of its link. When the thrust acts on another line, say below
`base_link`, thrust and drag make a couple and the vehicle pitches or rolls
under way. The coefficients are only valid about the point they were defined
at, so name that point, the **center of pressure**, in the link frame: where
the coefficients were identified or, for coefficients without coupling terms,
where the drag acts on the hull. The plugin then takes the velocity and the
current there and applies the drag there.

## Added mass

When a hull speeds up it also drags some water along, which makes it feel
heavier than it is. Gazebo models this with `<fluid_added_mass>` inside a
link's `<inertial>`. A URDF can't express that element, and a merged include
can't add it to a link that comes from the URDF; the Hydrodynamics plugin takes
it as `<xDotU>` and the like instead. For a small, slow boat it is
safe to leave out.

The convention here is the plugin's own coefficients, since only the DART physics
engine implements `<fluid_added_mass>`. They have a limit: the plugin applies them as a force from the acceleration, which is unstable once the added mass comes near the mass of the vehicle. In a test in a 0.5 m/s current, a 10 kg body agreed with `<fluid_added_mass>` to the millimeter at 5 kg of added mass, and diverged at 12 kg.

A measured added mass can be that large, in the heave or sway of an ROV for example. `<fluid_added_mass>` stayed stable in the same test at 12 kg. With DART, which the worlds here run, it is the way to use such a value, on a link described in SDF.

The plugin's Coriolis force from the added mass uses only the diagonal terms.

## Sources

- Fossen, T. I. (1994). *Guidance and Control of Ocean Vehicles*. Wiley.
- Fossen, T. I. (2011). *Handbook of Marine Craft Hydrodynamics and Motion Control*. Wiley. The model and its notation.
