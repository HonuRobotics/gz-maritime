# Waves

One wave field is shared by everything that needs it: physics, the renderer,
and future sensors. Wave models are plugins, and nothing that reads the waves
depends on a particular model, so adding a new wave model changes nothing
else. The full architecture, requirements and the guide to adding a wave
model are in
[WAVES_DESIGN.md](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/WAVES_DESIGN.md).

## Waves and physics today

```{figure} ../how-to/images/waves-through-hulls.jpg
:alt: Two views of the custom USV in a moderate sea. Left, over a wave trough, the hulls are completely out of the drawn water. Right, under a crest, the drawn water covers the hulls.

The custom USV at sea state 3. The drawn sea rises and falls around the
boat, but the boat stays on the flat water level.
```

Vehicles float on the **flat** water level at z = 0. The moving sea is drawn,
but its height doesn't push vehicles around yet, so in a rough sea the waves
pass through the hulls, as in the picture. That is why `open_water.sdf`
starts calm, at sea state 1: the picture then matches the physics. Buoyancy
that follows the waves is planned.
