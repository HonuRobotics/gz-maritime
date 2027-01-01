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
- `<period>` and `<gain>` set the sea by hand, without `<sea_state>`.
- `<seed>`, for the FFT model, picks the random sea; the same seed gives the same sea.
- `<update_rate>` is how often the waves advance, in Hz of simulation time. 0 advances them at every physics step, which is slower.

Every parameter, with its unit and default, is documented in the source, in the comments on the class in [`FftWavesSystem.cc`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_waves_provider_fft/src/FftWavesSystem.cc) and [`GerstnerWavesSystem.cc`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_waves_provider_gerstner/src/GerstnerWavesSystem.cc).

## Drawing the sea

The world includes `model://water_surface`, which draws whichever wave model the world runs.

Seen from above, the surface shows:

- The waves of the wave model, and wind ripples finer than its grid. The ripples are as strong as the wind that raises the world's sea state.
- The sky, mirrored by those slopes, and the water's own color.
- The sun's glitter and its light through steep crests. The sun is the world's first directional light that is on. Its `<diffuse>` color sets how bright the day is and its `<specular>` color how bright the glitter is, so an overcast world turns the glitter down there.
- Foam where the waves fold, and whitecaps on the sharpest crests, from sea state 4 up with the FFT model's default grid. `<whitecaps>0</whitecaps>` in the model's `<parameters>` draws none.

The ripples, the glitter and the whitecaps are drawn only: no sensor other than a camera sees them, and no vehicle feels them.

Its settings are documented in [`WaterVisual.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_waves_rendering/src/systems/WaterVisual.hh).

## Changing the waves while the simulation runs

The service `/world/default/wave/set_parameters` takes a `gz.msgs.Param` whose keys are the names inside `<wave>`; [Services and topics](../services-and-topics.md#examples) has the command.

A reset of the world keeps the last waves set, so vehicles go on riding them, but the drawn sea can go back to the world file's. Set the waves again to make the two agree. A reset also removes any vehicle spawned after the world started.
