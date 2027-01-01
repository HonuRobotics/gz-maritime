# Hydrodynamics

## Hydrodynamics parameters

A vehicle loads the plugin once for the link the water resists, here with the custom USV's values:

```xml
<plugin filename="gz-maritime-hydrodynamics-system"
        name="gz::sim::maritime::Hydrodynamics">
  <link_name>base_link</link_name>
  <xU>-20</xU>    <yV>-40</yV>    <zW>-30</zW>
  <kP>-20</kP>    <mQ>-20</mQ>    <nR>-15</nR>
  <xUabsU>-30</xUabsU>
  <yVabsV>-90</yVabsV>
  <zWabsW>-100</zWabsW>
  <kPabsP>-40</kPabsP>
  <mQabsQ>-40</mQabsQ>
  <nRabsR>-30</nRabsR>
</plugin>
```

- `<link_name>` is the link the forces act on. It is the only required setting.
- `<xU>`, `<xUabsU>` and the like are the [damping coefficients](#damping-coefficients).
- `<center_of_pressure>` is the point, in the link frame and in meters, that the coefficients are defined about: the velocity is taken there and the forces act there. It defaults to the link's origin.
- `<xDotU>`, `<yDotV>`, `<zDotW>`, `<kDotP>`, `<mDotQ>` and `<nDotR>` are the added mass for a physics engine other than DART, in kg for the first three and kg·m² for the others. The values are negative.

With DART, which the worlds here run, [added mass](../../explanation/hydrodynamics.md#added-mass) goes in the `<fluid_added_mass>` of the link that `<link_name>` names, with positive values. Set it in one place, not in both: it would count twice, and the plugin logs an error.

Every parameter, with its unit, is documented in the source, in [`Hydrodynamics.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_hydrodynamics/src/Hydrodynamics.hh).

## Damping coefficients

The names follow the SNAME convention: a lowercase letter for the force or moment, then a capital for the velocity that causes it.

| Motion | Linear | Unit | Quadratic | Unit |
|---|---|---|---|---|
| Surge (forward) | `<xU>` | kg/s | `<xUabsU>` | kg/m |
| Sway (sideways) | `<yV>` | kg/s | `<yVabsV>` | kg/m |
| Heave (vertical) | `<zW>` | kg/s | `<zWabsW>` | kg/m |
| Roll | `<kP>` | kg·m²/s | `<kPabsP>` | kg·m² |
| Pitch | `<mQ>` | kg·m²/s | `<mQabsQ>` | kg·m² |
| Yaw | `<nR>` | kg·m²/s | `<nRabsR>` | kg·m² |

- A negative coefficient resists the motion, and a positive one drives it. All default to 0.
- With `<xU>` = -20 and `<xUabsU>` = -30, the surge force at 2 m/s is -20 · 2 - 30 · 2 · 2 = -160 N.
- Mixed letters couple two motions: `<yR>` is the sway force from the yaw rate.
- The water's density is part of the coefficients; there is no separate setting for it.

[Hydrodynamics](../../explanation/hydrodynamics.md) explains the model, and [PROVENANCE.md](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_hydrodynamics/PROVENANCE.md) lists the differences from Gazebo's own plugin.
