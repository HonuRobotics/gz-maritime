# Underwater camera

## Underwater camera parameters

The underwater camera plugin goes inside an `rgbd_camera` sensor that has a `<topic>`:

```xml
<plugin filename="gz-maritime-underwater-camera-system"
        name="gz::sim::maritime::UnderwaterCamera">
  <exposure>auto</exposure>
</plugin>
```

It publishes `<topic>/underwater/image` (`gz.msgs.Image`, RGB 8 bit) and `<topic>/underwater/camera_info` (`gz.msgs.CameraInfo`); the sensor's own topics are unchanged.

- `<exposure>` is a gain on the light, or `auto`.
- `<white_balance>` set to `grey_world` takes the water's tint out.
- `<shot_noise>` and `<read_noise>` add the sensor's noise.
- `<forward_scatter>` blurs what is far.
- `<port>` is the port in front of the lens: `flat` refracts and magnifies, `dome` changes nothing.

Every parameter, with its unit, default and range, is documented in the source, in [`UnderwaterCamera.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_underwater_camera/src/systems/UnderwaterCamera.hh).

The water is the world's ([Underwater optics](water-optics.md)). Without it, above the water, or where the [underwater rendering](underwater-rendering.md) draws the water, only the exposure, the white balance and the noise apply, which by default change nothing. The plugin works only while its output has a subscriber.
