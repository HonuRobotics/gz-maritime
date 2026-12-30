# Underwater pressure (depth)

## Water pressure parameters

What a world says to the water pressure system,
`gz-maritime-water-pressure-system`, which serves the depth sensors
(`type="custom" gz:type="water_pressure"`). Each reads
`surface_pressure + density * g * depth` in pascals, with `g` the world's
gravity and `depth` below a flat, still surface; waves are ignored.

```xml
<plugin filename="gz-maritime-water-pressure-system"
        name="gz::sim::maritime::WaterPressure">
  <density>1000</density>
  <surface_z>0</surface_z>
</plugin>
```

- `<density>` sets the density of the water, fresh or salt.
- `<surface_z>` sets the height of the still water surface in the world. A sensor above it reads the surface pressure.

Every parameter, and the elements of the sensor itself, with units and defaults, are documented in the source, in [`WaterPressure.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_water_pressure/src/systems/WaterPressure.hh).

Keep the density and the
surface in step with the world's buoyancy; nothing ties them. An example of
the sensor is in the [gz_water_pressure README](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_water_pressure/README.md#the-sensor).
