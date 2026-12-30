# Surface camera glare

## Glare parameters

The glare plugin goes inside a `camera` sensor:

```xml
<plugin filename="gz-maritime-camera-effects-system"
        name="gz::sim::maritime::CameraGlare">
  <veil>0.35</veil>
  <bloom>0.5</bloom>
  <flare>0.4</flare>
</plugin>
```

- `<veil>` is the haze the sun throws over the whole image.
- `<bloom>` is how much the brightest parts bleed into what is next to them. It needs no sun.
- `<flare>` is the sun's glow, streak and ghosts.
- `<sun>` names the light that is the sun, if it is not the world's first directional light.

Every parameter, with its default and range, is documented in the source, in [`CameraGlare.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_camera_effects/src/systems/CameraGlare.hh). A sun under the horizon gives no veil and no flare.

## Changing the glare while the simulation runs

The topic is `.../glare/set`, a `gz.msgs.Param`, under the sensor's scoped name. Its keys are named after the elements, such as `flare` and `enabled`.

`.../glare/state`, also a `gz.msgs.Param`, reports the values, where the sun is in the image, and whether the pass is on the camera and drawing. The keys of both topics are in [`CameraGlare.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_camera_effects/src/systems/CameraGlare.hh).
