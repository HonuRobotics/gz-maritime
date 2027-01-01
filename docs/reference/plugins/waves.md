# Waves

What a world says to the wave system. One system runs per world, and the one it loads picks the wave model; [Waves](../../explanation/waves.md) says how the two differ.

| Plugin | Name | Wave model |
|---|---|---|
| `gz-sim-waves-fft-system` | `gz::sim::systems::FftWaves` | A random sea drawn from a wave spectrum, the one the worlds here run |
| `gz-sim-waves-gerstner-system` | `gz::sim::systems::GerstnerWaves` | A sum of Gerstner waves, with nothing random in it |

## Wave parameters

```xml
<plugin filename="gz-sim-waves-fft-system" name="gz::sim::systems::FftWaves">
  <update_rate>30</update_rate>
  <wave>
    <sea_state>3</sea_state>
  </wave>
</plugin>
```

- `<sea_state>` sets the whole sea from a WMO code, 0 (glassy) to 9. It overrides `<period>` and `<gain>`.
- `<period>` and `<gain>` set the sea by hand, without `<sea_state>`. For the FFT model, `<period>` sets the wind speed, and the wind sets the sea.
- `<seed>`, for the FFT model, picks the random sea; the same seed gives the same sea.
- `<update_rate>` is how often the waves advance, in Hz of simulation time. 0 advances them at every physics step, which is slower.

Every parameter, with its unit and default, is documented in the source, in the comments on the class in [`FftWavesSystem.cc`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_waves_provider_fft/src/FftWavesSystem.cc) and [`GerstnerWavesSystem.cc`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_waves_provider_gerstner/src/GerstnerWavesSystem.cc).

### The period of the FFT sea

The FFT model turns the period, given or from the sea state, into a wind speed by the Pierson-Moskowitz relation. The height follows the sea state. The period of the waves depends on the spectrum too, and the default, `tma` with 300 km of fetch, peaks at a longer one. Measured over 512 s with the default 200 m tile:

| Sea state | Peak period of the sea state | `tma` (default) | `pms` |
|---|---|---|---|
| 1 | 1.1 s | 4.7 s | 2.0 s |
| 3 | 4.7 s | 7.8 s | 4.7 s |
| 5 | 9.0 s | 11.4 s | 11.4 s |

For a period close to the sea state's in a moderate sea, set `<spectrum>pms</spectrum>`. The longest wave that fits the 200 m tile has a period of about 11.3 s, so the peak stays there in higher seas; a larger `<tile_size>` makes room for longer waves.

## Drawing the sea

The world includes `model://water_surface`, which draws whichever wave model the world runs. Its settings are documented in [`WaterVisual.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_waves_rendering/src/systems/WaterVisual.hh).

## Changing the waves while the simulation runs

The service `/world/default/wave/set_parameters` takes a `gz.msgs.Param` whose keys are the names inside `<wave>`; [Services and topics](../services-and-topics.md#examples) has the command.

A reset of the world keeps the last waves set, so vehicles go on riding them, but the drawn sea can go back to the world file's. Set the waves again to make the two agree. A reset also removes any vehicle spawned after the world started.
