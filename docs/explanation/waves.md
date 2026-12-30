# Waves

One wave field is shared by everything that needs it: physics, the renderer,
and future sensors. Wave models are plugins, and nothing that reads the waves
depends on a particular model, so adding a new wave model changes nothing
else.

The full architecture, requirements and the guide to adding a wave model are in
[Waves design](../design/waves.md), and the settings in [Waves](../reference/plugins/waves.md) in the Reference.

## The wave models

Each model builds the surface as a sum of wave components. Two ship, and a
world picks one:

- `gz_waves_provider_fft` is the high fidelity one, and the one
  `open_water.sdf` runs. It draws a random sea from a wave spectrum, computed
  by the [ehukai](../reference/ehukai.md) library. The same
  parameters and seed give the same sea.
- `gz_waves_provider_gerstner` is the fast one: an analytic sum of Gerstner
  waves, with nothing random in it.

One number, the sea state (WMO code 0 to 9), sets a realistic sea, and it can
[change while the simulation runs](../reference/services-and-topics.md#examples).

## Limits

- The waves are drawn but do not move vehicles in the worlds shipped here
  ([Waves and physics today](#waves-and-physics-today)).
- The FFT sea travels toward +x in every world: its `<direction>` parameter
  is read but not applied yet.
- With its default spectrum, the FFT sea has the height of its sea state but a longer period
  ([The period of the FFT sea](../reference/plugins/waves.md#the-period-of-the-fft-sea)).
- Only the FFT sea has foam.
- On runs of many hours, the FFT sea's animation gradually degrades.

## Waves and physics today

```{figure} ../how-to/images/waves-through-hulls.jpg
:alt: Two views of the custom USV in a moderate sea. Left, over a wave trough, the hulls are completely out of the drawn water. Right, under a crest, the drawn water covers the hulls.

The custom USV at sea state 3. The drawn sea rises and falls around the
boat, but the boat stays on the flat water level.
```

In gz-maritime's worlds, vehicles float on the **flat** water level at z = 0. The moving sea is drawn,
but its height doesn't push vehicles around, so in a rough sea the waves
pass through the hulls, as in the picture. That is why `open_water.sdf`
starts calm, at sea state 1: the picture then matches the physics.
[Buoyancy that follows the waves](buoyancy.md#buoyancy-that-follows-the-waves)
exists as `gz_waves_buoyancy`. None of gz-maritime's worlds run it; the BlueBoat's `blueboat_waves.sdf` does
([Launch and worlds](https://honurobotics.github.io/bluerobotics_models/lyrical/vehicles/blueboat/running.html)).
