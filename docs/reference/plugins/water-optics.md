# Underwater optics

## Water optics parameters

The world loads the water optics system and names the kind of water. Without the system, the world has clear water.

```xml
<plugin filename="gz-maritime-water-optics-system"
        name="gz::sim::maritime::WaterOptics">
  <jerlov>3C</jerlov>
  <visibility>8</visibility>
</plugin>
```

- `<jerlov>` is the Jerlov water type, below, `1C` by default.
- `<visibility>` sets how far you can see, in meters, by scaling the type. Clearer water turns bluer.
- `<daylight>` scales the daylight in the water; set it to 0 at night, when only lamps light the water.
- `<caustics>`, `<light_shafts>` and `<marine_snow>` add effects that the [underwater rendering](underwater-rendering.md) draws. Caustics and light shafts need waves.
- `<attenuation>`, `<backscatter>`, `<veil>` and `<diffuse_attenuation>` replace the coefficients the type gives, for example to match a data set.

Every parameter, with its unit, default and range, is documented in the source, in [`WaterOptics.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_water_optics/src/systems/WaterOptics.hh). A bad value, such as an unknown type or a visibility out of range, is an error in the log, and the world has clear water until a good message comes on the topic below.

The Jerlov types, with how far a black target can be seen in each:

| Type | Water | Visibility |
|---|---|---|
| `I` | Clearest open ocean | about 100 m |
| `IA` | Clear open ocean | about 95 m |
| `IB` | Clear open ocean | about 46 m |
| `II` | Open ocean | about 11 m |
| `III` | Turbid open ocean | about 4 m |
| `1C` | Clearest coastal | about 10 m |
| `3C` | Coastal | about 4 m |
| `5C` | Coastal | about 3 m |
| `7C` | Turbid coastal | about 1.7 m |
| `9C` | Most turbid coastal | about 1.3 m |

For open ocean use `IB`, with a `<visibility>` if it should be murkier. `II` and `III` follow a published model that scatters more than measured open ocean, so `III` comes out as murky as a harbor.

The coefficients of each type, per color, and their sources are in [`Jerlov.cc`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_water_optics/src/Jerlov.cc). [`Jerlov.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_water_optics/include/gz/sim/water_optics/Jerlov.hh) says what each one means and how the visibility follows from them.

A system that sees through water keeps a `gz::sim::water_optics::WaterOpticsSampler`, from the `gz_water_optics` library.

## Changing the water while the simulation runs

The water changes while the simulation runs on the topic `/world/<world>/water_optics/set`, a `gz.msgs.Param` with most of the plugin's elements as keys, such as `jerlov`, `visibility` and `daylight`. A type is a string, and a per-channel value a string `"r g b"`. An empty string removes a visibility or a per-channel value, going back to what the type gives. A message is applied whole or not at all.

The resolved optics are published on `/world/<world>/water_optics_info` as `gz.msgs.Param`. The keys of both topics are in [`WaterOptics.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_water_optics/src/systems/WaterOptics.hh).

```bash
gz topic -t /world/default/water_optics/set -m gz.msgs.Param \
  -p 'params {key: "jerlov" value {type: STRING string_value: "7C"}}'
gz topic -e -t /world/default/water_optics_info -n 1
```

## Silt

Clouds of sediment in the water, stirred up from the seabed. The world loads the silt system, and a vehicle says where its thrusters are. The [underwater rendering](underwater-rendering.md) draws the clouds; without it they are in the world but not seen.

```xml
<!-- In the world -->
<plugin filename="gz-maritime-silt-system" name="gz::sim::maritime::Silt">
  <settle_time>30</settle_time>
</plugin>
<!-- In the vehicle's model -->
<plugin filename="gz-maritime-silt-system" name="gz::sim::maritime::SiltWash">
  <seabed_z>-6</seabed_z>
  <nozzle><link>thruster5</link><joint>thruster5_joint</joint></nozzle>
</plugin>
```

- `<settle_time>`, `<spread>`, `<rise>`, `<start_radius>` and `<colour>` set how a cloud settles, spreads and rises, how big a fresh puff is, and the sediment's color. All are optional.
- `<seabed_z>` is the world z of the seabed, a flat plane, and is required. `<reach>` and `<rate>` set how far a wash still moves sediment and how much.
- `<nozzle>`, one per thruster, names the `<link>` the wash leaves from and the `<joint>` whose speed says how hard and which way.

The world keeps at most 8 clouds: sediment stirred up inside a young cloud joins it. A wash stirs the seabed where it meets it, less the farther the nozzle is, and nothing past the reach or when it does not point down.

Every parameter, with its unit and default, is documented in the source, in [`Silt.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_water_optics/src/systems/Silt.hh).

`/world/<world>/silt/emit` (`gz.msgs.Param`) stirs sediment up at a point: `x`, `y`, `z` (world, m) and `amount` (m²; 1 hides what is behind it for a few seconds). `clear`, with any value, takes every cloud away. `/world/<world>/silt/state` (`gz.msgs.Param`) has `count`, the clouds, and `amount`, the sediment in the water.

```bash
gz topic -t /world/default/silt/emit -m gz.msgs.Param -p '
  params {key: "x" value {type: DOUBLE double_value: 2}}
  params {key: "y" value {type: DOUBLE double_value: 0}}
  params {key: "z" value {type: DOUBLE double_value: -6}}
  params {key: "amount" value {type: DOUBLE double_value: 1}}'
```
