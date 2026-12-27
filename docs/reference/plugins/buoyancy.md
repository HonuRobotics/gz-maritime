# Buoyancy

## Buoyancy markup

What a model says to the buoyancy system, and what a world says to it.

| Where | Markup | Meaning |
|---|---|---|
| A `<collision>` in a model | `gz:buoyancy="true"` (with `xmlns:gz="http://gazebosim.org/schema"` on the root) | This shape displaces water. A link with any marked collision floats by its marked collisions alone, in nested models too. |
| A URDF | The same `<collision>`, inside a `<link>` in a model-level `<gazebo>` block | The only place the conversion keeps the attribute; on a URDF collision or under `<gazebo reference>` it is dropped. |
| The same `<collision>` | `<surface><contact><collide_bitmask>0x00</collide_bitmask></contact></surface>` | The shape touches nothing; recommended for every mark. |
| The world plugin | `<enable_by_default>false</enable_by_default>` | Unmarked collisions never float. Defaults to `true` with no `<enable>` list and `false` with one. |
| The world plugin | `<enable>model</enable>`, `<enable>model::link</enable>` | Unmarked collisions of the named model or link float. Names as spawned. |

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
