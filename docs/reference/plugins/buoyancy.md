# Buoyancy

## Buoyancy markup

What a model says to the buoyancy system.

| Where | Markup | Meaning |
|---|---|---|
| A `<collision>` in a model | `gz:buoyancy="true"` (with `xmlns:gz="http://gazebosim.org/schema"` on the root) | This shape displaces water. A link with any marked collision floats by its marked collisions alone, in nested models too. |
| A URDF | The same `<collision>`, inside a `<link>` in a model-level `<gazebo>` block | The only place the conversion keeps the attribute; on a URDF collision or under `<gazebo reference>` it is dropped. |
| The same `<collision>` | `<surface><contact><collide_bitmask>0x00</collide_bitmask></contact></surface>` | The shape touches nothing; recommended for every mark. |

## Buoyancy parameters

The world describes the fluid, here seawater with air above z = 0:

```xml
<plugin filename="gz-maritime-buoyancy-system"
        name="gz::sim::maritime::Buoyancy">
  <graded_buoyancy>
    <default_density>1025</default_density>
    <density_change>
      <above_depth>0</above_depth>
      <density>1</density>
    </density_change>
  </graded_buoyancy>
  <enable_by_default>false</enable_by_default>
</plugin>
```

- `<graded_buoyancy>` sets the density of the water, and of the air above it.
- `<enable_by_default>` and `<enable>` decide what floats besides the marked collisions, as the next section shows.

Every parameter, with its unit and default, is documented in the source, in [`Buoyancy.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_buoyancy/src/Buoyancy.hh).

## Unmarked collisions

Marked collisions float in every mode. The tags only decide what happens to
the **unmarked** ones:

| `<enable>` list | `<enable_by_default>` | Unmarked collisions |
|---|---|---|
| none | not set | **All float.** Every collision of every model, as in stock Gazebo. |
| present | not set | The listed models or links float. |
| none | `false` | **None float.** Only marked collisions do. Recommended. |
| present | `true` | All float; the list changes nothing. |

The recommended mode is the one that needs to know nothing about your
vehicles. The `<enable>` list still works, for a vehicle whose model you can't
edit, and takes names as spawned: `<enable>blueboat::hull_displacement</enable>`.

## Plugin name

This is Gazebo's own buoyancy system plus the marked-collision change
([gz-sim 229ec07e](https://github.com/gazebosim/gz-sim/commit/229ec07e673b6317fec57af50fd652bcd9bde0ed)),
carried by `gz_buoyancy` until a Gazebo release ships it. When it does, the
plugin line becomes `gz-sim-buoyancy-system` / `gz::sim::systems::Buoyancy`
and nothing else changes.
