# Camera pipeline

## Camera pipeline parameters

What the camera pipeline plugin, `gz::sim::maritime::CameraPipeline` in
`gz-maritime-camera-effects-system`, takes. It goes inside a `camera` sensor.

| Element | Default | Range | What |
|---|---|---|---|
| `<readout_time>` | 0 | 0 to 0.1 s | A rolling shutter: the time from reading the first row to the last. 0 is a global shutter. |
| `<vignette>` | 0 | 0 to 1 | How much darker the corners are than the middle. |
| `<exposure>` | 0 | -6 to 6 stops | Each stop doubles the light. |
| `<white_balance>` | `1 1 1` | 0 to 8 each | Gains on red, green and blue: a balance set for another light gives a cast. |
| `<noise>` | 0 | 0 to 1 | Sensor noise: grain that grows with the square root of the light, as photon noise does, on a floor of read noise; each channel its own, new every frame. |
| `<compression>` | 0 | 0 to 1 | How a video link short of bit rate looks: colour kept per block of 8 pixels, detail quantized inside the block, and banding. |
| `<seed>` | 1 | | Of the noise, with the sensor's name: the same camera, seed and frame times give the same noise, and two cameras never draw the same grain, whatever their seeds. |
| `<enabled>` | true | | Draw it. |

Values out of range are clamped.

## Changing the pipeline while the simulation runs

The topic is `.../pipeline/set`, a `gz.msgs.Param`, under the sensor's
scoped name.

The white balance goes as `white_balance_r`, `white_balance_g` and
`white_balance_b`. `.../pipeline/state` reports the values and how fast
the camera turns.

The [package README](https://github.com/HonuRobotics/gz-maritime/tree/lyrical/gz_camera_effects)
lists every key.
