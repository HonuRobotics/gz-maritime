# Surface camera lens drops

## Lens drops parameters

The lens drops plugin goes inside a `camera` sensor:

```xml
<plugin filename="gz-maritime-lens-drops-system"
        name="gz::sim::maritime::LensDrops">
  <rain_rate>10</rain_rate>
  <focus>0.5</focus>
</plugin>
```

- `<rain_rate>` is the rain, in mm/h: 2 is light rain, 10 moderate, 50 a downpour.
- `<exposure>` is how open the lens is to the rain; lower it for a lens behind a hood.
- `<focus>` goes from drops on the lens itself, out of focus, to drops on a window ahead of it, sharp.
- `<contact_angle>` and `<slide_radius>` describe the glass. For a water-repellent coating, raise the first and lower the second.
- `<mask>` publishes a mask of where the drops are, below.

Every parameter, with its unit, default and range, is documented in the source, in [`LensDrops.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_lens_drops/src/systems/LensDrops.hh).

## Changing the drops while the simulation runs

The topic is `.../lens_drops/set`, a `gz.msgs.Param`, under the sensor's scoped name.

- **Values:** most elements are keys, such as `rain_rate`, `focus` and `enabled`.
- **Wiping the lens:** a non-zero `clear` wipes it, as a wiper would.
- **One drop:** `add_x`, `add_y` and `add_radius` together put one drop on the lens, which is handy for testing a perception pipeline.

The keys and their ranges are in [`LensDrops.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_lens_drops/src/systems/LensDrops.hh).

## State

The plugin reports the lens on `.../lens_drops/state`, a `gz.msgs.Param`: the values, the number of drops (`count`), how much rain moves into the lens (`flux`), and more, all listed in [`LensDrops.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_lens_drops/src/systems/LensDrops.hh).

`attached` turns true once the render pass is on the camera. If it stays false while the camera publishes images, the server's log says why, under `[LensDrops]`. A shader that fails is in the log too.

## Mask

With `<mask>true</mask>`, the plugin also publishes `.../lens_drops/mask`, a `gz.msgs.Image`. It is a gray image at the drop map's size, smaller than the camera's image unless `<map_scale>` is 1, and is 255 where a drop is. It is published with each frame that shows drops, while someone subscribes, and stamped as that frame. A dry lens publishes no mask.
