# Water pressure

## Water pressure parameters

What a world says to the water pressure system,
`gz-maritime-water-pressure-system`, which serves the depth sensors
(`type="custom" gz:type="water_pressure"`). Each reads
`surface_pressure + density * g * depth` in pascals, with `g` the world's
gravity and `depth` below a flat, still surface; waves are ignored.

| Markup | Meaning |
|---|---|
| `<density>` | Density of the water, kg/m³, default 1000. Sea water is about 1025. |
| `<surface_z>` | World z of the still water surface, m, default 0. Above it a sensor reads the surface pressure. |
| `<surface_pressure>` | Pressure of the air on the surface, Pa, default 101325. |

A value that is not a finite number, or a density that is not above zero,
is an error that names it, and its default stays. Keep the density and the
surface in step with the world's buoyancy; nothing ties them. The sensor's
own markup is in `gz_water_pressure`'s README.
