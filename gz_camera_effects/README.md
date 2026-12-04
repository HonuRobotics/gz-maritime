# gz_camera_effects

What a real camera does to an image that a renderer's camera does not.
Each effect is a plugin inside a `<sensor type="camera">` that adds a full
screen pass to that camera.

- **Glare** (`gz::sim::maritime::CameraGlare`): what the lens does with
  the sun and with bright things: veiling glare, bloom and the sun's
  flare.

The plugins are in one library, `gz-maritime-camera-effects-system`. Only
its small Ogre Next bridge, `camera-pass-ogre2-bridge`, links
gz-rendering's ogre2 component; the plugins load it with `dlopen` on the
render thread (see `gz_waves_rendering` for why).

## Glare

```xml
<sensor name="camera" type="camera">
  <camera>...</camera>
  <plugin filename="gz-maritime-camera-effects-system"
          name="gz::sim::maritime::CameraGlare">
    <veil>0.35</veil>
    <bloom>0.5</bloom>
    <flare>0.4</flare>
  </plugin>
</sensor>
```

| Element | Default | Range | What |
|---|---|---|---|
| `<veil>` | 0.35 | 0 to 1 | Veiling glare: the haze the sun throws over the whole image, most around the sun, more the nearer the sun is to the lens's axis. |
| `<bloom>` | 0.5 | 0 to 1 | How much the brightest parts of the image bleed into what is next to them. A wide bright area keeps its level: its edge glows. It needs no sun. |
| `<flare>` | 0.4 | 0 to 1 | The sun's glow, the streak across it, and the ghosts on the line through the middle of the image. |
| `<threshold>` | 0.8 | 0.1 to 1 | What counts as bright for the bloom, of full white. |
| `<sun>` | | | The name of the light that is the sun. Default: the world's first directional light that is on. |
| `<enabled>` | true | | Draw it. |

Values out of range are clamped.

### How it works

- **The sun.** Each step the system finds the sun among the world's
  lights (looked for again five times a second), and where it falls in
  the camera's image: a Gazebo camera looks along its +x, its image's
  right is -y and its down is -z. A sun that is off, beside or behind the
  camera, or under the horizon (its light points up), gives no veil and
  no flare.
- **The pass** goes first among the camera's passes, before its noise and
  distortion: the lens comes before the sensor. With `gz_lens_drops` on
  the same camera, the one configured last is first. It is on only while
  there is something to draw: bloom, or veil or flare with a sun in front.
- **Light.** The pass adds light in the renderer's linear space, before
  the image is encoded, so a glare over a dark scene is not washed out by
  the encoding.

### Topics

With `<sensor>` the sensor's scoped name, for example
`/world/default/model/boat/link/camera_link/sensor/camera`:

- **`<sensor>/glare/set`**, a `gz.msgs.Param`: `veil`, `bloom`, `flare`,
  `threshold` and `enabled`, each a number. An unknown key, or a value
  that is not a number, is skipped with a warning; the rest applies.
- **`<sensor>/glare/state`**, a `gz.msgs.Param`, every 0.2 s of simulation
  time: the parameters; `sun_u` and `sun_v`, where the sun is in the image
  (0 to 1 across and down when inside); `sun_angle`, rad off the camera's
  axis, -1 with no sun; `sun_in_frame`; `sun_brightness`; `attached`, true
  once the pass is on the camera; `drawing`, whether it was on for the
  last frame.

## Cost

On an NVIDIA RTX 3080, a 1920x1080 camera at 30 Hz over FFT waves,
unthrottled: a real time factor of 2.47 with the pass off and 2.43 to 2.46
with glare on, toggled twice in one session. Off, the pass costs nothing.

## Limitations

- **Nothing stands in front of the sun.** The pass has no depth, so a
  building or a hull between the camera and the sun does not stop its
  veil or its flare. Turn `flare` and `veil` down on the topic where that
  matters.
- **The sun is not drawn**, only its glare: with `flare` at 0 a camera
  looking at the sun sees the sky there.
- **Under water** the glare is as in air.
- **The ghosts** are four fixed ones, not a lens's own.
- **Plain cameras, ogre2 on OpenGL only.** The GUI's view is not touched.

## Tests

```bash
colcon test --packages-select gz_camera_effects && colcon test-result --verbose
```

- **`glare_test`**, without a world: the parameters made safe; the sun in
  the image of a level camera, a turned one and a rolled one, at the edge
  and behind; no sun from nonsense; when there is something to draw.
- **`camera_effects_test`**, in worlds stepped from the test. Without
  rendering: where the system says the sun is, with a first light that is
  off passed over; no sun from a light under the horizon; the set topic;
  the plugin on an IMU refused; a camera spawned at run time. Rendered
  (needs a GPU; skips without one, or fails with
  `GZ_CAMERA_EFFECTS_EXPECT_GPU` set): with the sun off the middle of the
  image both ways, the glare within 2 pixels of where the system says the
  sun is, a veil far from it, and the image unchanged with the pass
  disabled or with nothing to draw; a sun behind the camera not showing;
  the bloom next to a bright panel, with the panel's own level kept.
