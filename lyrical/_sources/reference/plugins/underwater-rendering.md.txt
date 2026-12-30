# Underwater rendering

Include `model://underwater_optics` (from `gz_underwater_rendering`) in a world with [water optics](water-optics.md), and every ogre2 camera, and the GUI's 3D view, sees through the water: the same model as the underwater camera, per fragment, on the GPU.

```xml
<include>
  <uri>model://underwater_optics</uri>
</include>
```

The model carries the plugin, which takes two settings:

- `<enabled>` set to `false` starts with the water not drawn. A `gz.msgs.Boolean` on `/world/<world>/underwater_rendering/enable` turns it on and off while running.
- `<quality>`, `low`, `medium` or `high`, trades speed for finer lamp beams and light shafts. `low` also draws marine snow less far and lights fewer lamps.

What each quality sets, and the defaults, are documented in the source, in the comment on the class in [`UnderwaterRendering.cc`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_underwater_rendering/src/systems/UnderwaterRendering.cc). To change a setting, put the plugin on a visual of your own instead of including the model, as in the [package README](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_underwater_rendering/README.md#quality-and-speed).

- **Cameras above the water** see as in air. Lamps are included, lit as Ogre lights them, but cast no shadows while the water is drawn.
- **An underwater camera plugin** in the same world applies only its own response while the rendering is on.
- **Depth** is measured below the wave over each camera.
- **What is drawn through the water** is what PBS shades and what is unlit (particles). Terrain is drawn as in air.
- **Open water**: looking at nothing, a camera under water sees the veil.
- **The water surface from below** shows Snell's window, faded by the water.
- **Lamps**: a spot or point light with `lamp` in its own name is a lamp, up to four (fewer at low quality), the first by name. Its light fades both ways through the water and its beam is drawn, and it casts no shadow, in air too.
- **Other lights** are lit by Ogre and, under water, fade with the daylight. For night, set `<daylight>0` in the water optics.
