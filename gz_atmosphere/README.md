# gz_atmosphere

What a world's air does to light: fog (or haze) and rain, as a recipe on
the world that any system can read. The world owns it, as it owns its wind
and its water; the renderers draw it for every camera.

- **Core** (`gz_atmosphere`, a library): the recipe (`AtmosphereData`), the
  `AtmosphereOptics` component (not gz-sim's own `Atmosphere`, which is
  the SDF's temperature and pressure), and the optics.
- **System** (`gz-maritime-atmosphere-system`): owns the recipe, takes
  changes on a topic and publishes it as ground truth.

Drawing is `gz_underwater_rendering`'s (everything PBS shades) and
`gz_waves_rendering`'s (the water surface): see the first one's README.

## The air a world sets

```xml
<plugin filename="gz-maritime-atmosphere-system"
        name="gz::sim::maritime::Atmosphere">
  <visibility>300</visibility>
  <rain_rate>20</rain_rate>
</plugin>
```

| Element | Meaning |
|---|---|
| `<visibility>` | How far a black target can be told from the horizon, m (the meteorological range). Default 0: no fog. |
| `<fog_colour>` | The colour far things fade to, `r g b`, 0 to 1, as displayed. Default `0.78 0.80 0.82`. |
| `<rain_rate>` | The rain, mm/h, default 0, up to 1000. It hides far things too. |

Without the system the world has clear, dry air. A visibility or a rain
that is negative or not a number, or a colour that is not three numbers,
is an error: the world then has clear air, all of it, until a good message
comes on the set topic. A colour or a rain out of range is held to it,
with a warning.

## What it computes

- **Fog** loses light by Koschmieder's law: the extinction is
  `3.912 / visibility` per metre, so 2 % of a thing's contrast is left at
  the visibility, which is how the visibility is defined. A thing at range
  `d` shows as `colour e^(-σd) + fog (1 - e^(-σd))`.
- **Rain** adds `0.312 R^0.67` per km to the extinction, `R` in mm/h
  (Atlas, 1953, as it is usually quoted; not checked against the paper):
  25 mm/h alone leaves about 1.4 km.
- **How thick the rain is drawn** (`StreakChance`): the chance of a streak
  in a cell of the renderers' grid, the square root of the rain, 0.5 at
  100 mm/h and no more. A look, not a measurement.

## Change it while running

```bash
gz topic -t /world/default/atmosphere/set -m gz.msgs.Param \
  -p 'params {key: "visibility" value {type: DOUBLE double_value: 150}}'
```

Keys as the elements; the numbers as numbers or strings holding one, the
colour as a string `"r g b"`. A message applies whole or not at all, and
one that leaves the air as it is changes nothing: the component is written
on a change only.

## Ground truth

`/world/<world>/atmosphere_info` (`gz.msgs.Param`): `visibility`,
`rain_rate`, `fog_colour`, the resolved `extinction` (1/m) and
`generation`, on every change and once a second of wall time.

## Limits

- One air for the whole world: no banks of fog, no showers.
- The rain does not wet anything but a lens, and the wind does not slant
  it. A lens with `gz_lens_drops` and no rain rate of its own takes the
  world's.
- Lidars and other sensors do not see the fog or the rain.

## Tests

```bash
colcon test --packages-select gz_atmosphere
```

- `atmosphere_core_test`: Koschmieder's law and its inverse; the rain's
  extinction; how thick the rain is drawn; a spec resolved, refused and
  held to its ranges; the component's text form.
- `atmosphere_test`, in running worlds: the recipe written once and not
  again; the set topic, whole or not at all, numbers as text, the same air
  no change; the ground truth; a bad world file as clear air; no system,
  no component; a reset.
