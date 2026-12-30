# Camera pipeline

## Camera pipeline parameters

The camera pipeline plugin goes inside a `camera` sensor:

```xml
<plugin filename="gz-maritime-camera-effects-system"
        name="gz::sim::maritime::CameraPipeline">
  <noise>0.3</noise>
  <readout_time>0.02</readout_time>
  <compression>0.4</compression>
</plugin>
```

- `<noise>` adds grain, as in low light or at high gain.
- `<readout_time>` gives a rolling shutter: the time, in seconds, to read the image from the first row to the last.
- `<compression>` looks like a video link short of bit rate.
- `<vignette>` darkens the corners.
- `<exposure>` makes the image brighter or darker, in stops.
- `<white_balance>` gives a color cast, by gains on red, green and blue.

Every parameter, with its unit, default and range, is documented in the source, in [`CameraPipeline.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_camera_effects/src/systems/CameraPipeline.hh).

## Changing the pipeline while the simulation runs

The topic is `.../pipeline/set`, a `gz.msgs.Param`, under the sensor's scoped name. Its keys are named after the elements, such as `noise` and `compression`, except the white balance, which goes as `white_balance_r`, `white_balance_g` and `white_balance_b`. For a camera on a mount the simulation does not move, keys such as `yaw_rate` add to how fast it turns.

`.../pipeline/state`, also a `gz.msgs.Param`, reports the values and how fast the camera turns. The keys of both topics are in [`CameraPipeline.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_camera_effects/src/systems/CameraPipeline.hh).
