# gz_water_optics

What the world's water does to light.

A camera under water does not see what a camera in air sees: the water
between the lens and an object dims the object's light, red first; it adds a
veil of its own colour that grows with range; and the daylight that lights
the object has already faded on its way down. This package is where a world
says what its water is like, once, so every camera in it, and later every
sensor that looks through water, sees the same water.

It does not draw anything itself. The underwater camera (`gz_underwater_camera`,
next) and the GPU path read it.

## The water a world sets

`gz-maritime-water-optics-system` (`gz::sim::maritime::WaterOptics`) is a
world system:

```xml
<plugin filename="gz-maritime-water-optics-system"
        name="gz::sim::maritime::WaterOptics">
  <jerlov>3C</jerlov>              <!-- the kind of water -->
  <visibility>5</visibility>       <!-- optional: how far you can see, m -->
</plugin>
```

The parameters, their units, defaults and ranges, and what happens to a bad value, are documented in the source, in [`WaterOptics.hh`](src/systems/WaterOptics.hh).

### What a water type means

Each type carries, per colour channel (red 625 nm, green 525 nm, blue
450 nm), its absorption a, its scattering b and the diffuse attenuation of
daylight K_d, from Solonenko and Mobley (2015), "Inherent optical properties
of Jerlov water types", *Applied Optics* 54(17). The system turns them into
the four numbers a camera needs:

| Quantity | From the type | Meaning |
|---|---|---|
| attenuation, β^D | c = a + b | How fast an object's light fades with range |
| backscatter, β^B | c = a + b | How fast the veil builds up with range |
| veil, B∞ | b / c | The veil's colour, as a fraction of the daylight |
| diffuse attenuation, K_d | K_d | How fast the daylight fades with depth |

![The presets](../docs/design/images/uw-jerlov-presets.svg)

### Visibility

People describe water as "5 m visibility". `<visibility>` uses the standard
relation of Zaneveld and Pegau (2003), visibility = 4.8 / c in the green: it
scales what a, b and K_d have above pure water's (type `I`), every channel
by the same factor. Clearer water turns bluer, as real water does, and none
is clearer than pure water: a visibility beyond about 100 m is an error, and
so is one for type `I` itself. With no `<jerlov>`, it scales type `1C`. An explicit `<attenuation>` wins over it, with a warning.

## Change it while running

Send a `gz.msgs.Param` to `/world/<world>/water_optics/set`. The keys are the
names of the elements but `<publish_rate>`; a type and the per-channel values
go as strings, the numbers as numbers:

```bash
gz topic -t /world/default/water_optics/set -m gz.msgs.Param \
  -p 'params {key: "jerlov" value {type: STRING string_value: "7C"}}'
gz topic -t /world/default/water_optics/set -m gz.msgs.Param \
  -p 'params {key: "visibility" value {type: DOUBLE double_value: 3}}'
```

An empty string removes a visibility or an explicit value. A message
applies whole or not at all: one bad key and nothing changes. The details are
in [`WaterOptics.hh`](src/systems/WaterOptics.hh).

With `kai_bringup`'s simulation launch, the topic is bridged to ROS as a
`ros_gz_interfaces/msg/ParamVec`:

```bash
ros2 topic pub --once /world/default/water_optics/set \
  ros_gz_interfaces/msg/ParamVec \
  '{params: [{name: jerlov, value: {type: 4, string_value: "7C"}}]}'
```

## Ground truth

`/world/<world>/water_optics_info` (`gz.msgs.Param`): the water as resolved,
with the visibility and the four quantities above per channel. The keys are
in [`WaterOptics.hh`](src/systems/WaterOptics.hh).

```bash
gz topic -e -t /world/default/water_optics_info -n 1
ros2 topic echo --once /world/default/water_optics_info   # bridged, as a ParamVec
```

## For a system that sees through water

Keep a `gz::sim::water_optics::WaterOpticsSampler`, call `Sync` once per
step or frame, then ask:

| Call | Returns |
|---|---|
| `Depth(position, time)` | Depth below the local water surface, m (negative above it) |
| `Veil(depth)` | daylight · B∞ exp(−K_d depth): the veil there, zero above the surface and at night |
| `Data()` | The optics themselves: β^D, β^B, B∞ and K_d per channel |

A camera at depth z sees an object of colour J (as lit) at range r as

```
I = J · exp(−β^D r) + Veil(z) · (1 − exp(−β^B r))
```

`Depth` is the same in every process, up to the wave source's update
rate. Where the wave field's engine is not there (the GUI and the sensors
receive the wave recipe only), and on any thread but the one that calls
`Sync`, the sampler builds one of its own from the recipe, as the water's
visual does. That engine goes to the exact time, while the source's holds
its last update: on a 1.2 m FFT sea updated at the default 30 Hz the two
differ by up to 7 cm, so a camera on the server and the drawn water can
sit that far apart. With Gerstner waves, or `update_rate` 0, they agree.
It needs the wave engine registered in that process: the wave systems do
it on the server, and the water surface model's plugin in the GUI. One
registered later is picked up then.

One thread calls `Sync`, always the same, at a time the simulation is not
advancing the waves (a system's `PreUpdate` or `PostUpdate`); every other
call is safe from any thread.

A world without the system has clear water: nothing fades and there is no
veil.

`gz/sim/water_optics/Sunlight.hh` has what everything that draws the
sunlight under the water shares, so it is written once: `SunlightInWater`,
the sun bent at the surface by Snell's law, with none of it from the
horizon or below; `CausticPhases`, the phases of the pattern the waves
draw, for the caustics and the light shafts; `WaveFocus`, how much of
either a sea of a given height shows; and `SetDrawnShafts` and
`GetDrawnShafts`, by which the renderer tells the water surface's shader
the light shafts it draws.

## Tests

```bash
colcon test --packages-select gz_water_optics
```

- `water_optics_core_test`: the table's values pinned; every type present
  and in order; c, the veil and the visibility derived from a type, and one
  case by hand; visibility giving exactly the distance asked, scaling what
  the type has above pure water; explicit values overriding tag by tag, and
  all four ignoring the type; the errors; the sampler's closed forms, its
  copy on a new generation only, and depth below the wave from the recipe
  alone, as in the GUI; the sun under the water by Snell's law, none from below
  the horizon; the pattern's phases wrapped without a jump.
- `water_optics_test`, in running worlds: the recipe written; the set topic
  and the ground truth; bad messages and messages that change nothing
  leaving the generation as it was, each checked with a marker sent after
  it; numbers as integers and strings; a reset; the ground truth while
  paused, and on a change only at a rate of 0; clear water without the
  system, and with a bad world file until a good message; depth below a
  Gerstner wave.

## Sources

- Solonenko, M. G. and Mobley, C. D. (2015). Inherent optical properties of
  Jerlov water types. *Applied Optics* 54(17), 5392–5401. The values are
  taken from the Apache-2.0 transcription of its tables in
  [tishibashi-cpu/jerlov](https://github.com/tishibashi-cpu/jerlov), which
  checks them against the paper's equations, and they match the paper's
  tables (`II` and `III` are its model's, which scatters more than measured
  open ocean); 5C at 625 nm, whose printed
  row is corrupted, uses Williamson and Hollins (2022), *Applied Optics* 61,
  9951, and Jerlov, *Marine Optics* (1976). See `src/Jerlov.cc`.
- Zaneveld, J. R. V. and Pegau, W. S. (2003). Robust underwater visibility
  parameter. *Optics Express* 11(23), 2997–3009.
- Akkaynak, D. and Treibitz, T. (2018). A revised underwater image formation
  model. *CVPR*.
