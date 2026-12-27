# Glare

## Glare parameters

What the glare plugin, `gz::sim::maritime::CameraGlare` in
`gz-maritime-camera-effects-system`, takes. It goes inside a `camera` sensor.

| Element | Default | Range | What |
|---|---|---|---|
| `<veil>` | 0.35 | 0 to 1 | Veiling glare: the haze the sun throws over the whole image, most around the sun, more the nearer the sun is to the lens's axis. |
| `<bloom>` | 0.5 | 0 to 1 | How much the brightest parts of the image bleed into what is next to them. A wide bright area keeps its level: its edge glows. It needs no sun. |
| `<flare>` | 0.4 | 0 to 1 | The sun's glow, the streak across it, and the ghosts on the line through the middle of the image. |
| `<threshold>` | 0.8 | 0.1 to 1 | What counts as bright for the bloom, of full white. |
| `<sun>` | | | The name of the light that is the sun. Default: the world's first directional light that is on. |
| `<enabled>` | true | | Draw it. |

Values out of range are clamped. A sun under the horizon gives no glare.

## Changing the glare while the simulation runs

The topic is `.../glare/set`, a `gz.msgs.Param`, under the sensor's scoped
name.

`.../glare/state` reports where the sun is in the image (`sun_u`,
`sun_v`), its angle off the camera's axis, and whether the pass is on the
camera and drawing.

The [package README](https://github.com/HonuRobotics/gz-maritime/tree/lyrical/gz_camera_effects)
lists every key.
