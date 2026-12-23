# gz_camera_effects

What a real camera does to an image that a renderer's camera does not.
Each effect is a plugin inside a `<sensor type="camera">` that adds a full
screen pass to that camera.

- **Glare** (`gz::sim::maritime::CameraGlare`): what the lens does with
  the sun and with bright things: veiling glare, bloom and the sun's
  flare.
- **Pipeline** (`gz::sim::maritime::CameraPipeline`): what the sensor and
  the electronics behind it do: a rolling shutter, vignetting, exposure
  and white balance, sensor noise and compression.

| Library | What |
|---|---|
| `gz-maritime-camera-effects-system` | The plugins, one per effect. |
| `gz_camera_effects` | `CameraPassClient`: what a plugin inside a camera sensor links to put a full screen pass on its camera. Other packages link it too (`gz_lens_drops`); see [A pass of your own](#a-pass-of-your-own). |
| `camera-pass-ogre2-bridge` | The render pass. It is the only library that links gz-rendering's ogre2 component; the client loads it with `dlopen` on the render thread (see `gz_waves_rendering` for why). |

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
- **The pass** goes before the camera's own passes, its noise and
  distortion: the lens comes before the sensor. With `gz_lens_drops` on
  the same camera the drops come first, whichever plugin is first in the
  file: they are on the glass, in front of the lens. It is on only while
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
  last frame; `plugin_cameras`, how many cameras of gz_sensors_rosidl_buffer
  have the pass too (see below).

## Pipeline

```xml
<sensor name="camera" type="camera">
  <camera>...</camera>
  <plugin filename="gz-maritime-camera-effects-system"
          name="gz::sim::maritime::CameraPipeline">
    <readout_time>0.02</readout_time>
    <noise>0.3</noise>
    <compression>0.4</compression>
  </plugin>
</sensor>
```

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

At its defaults the image comes out as rendered and the pass is off.
Values out of range are clamped.

### How it works

- **The rolling shutter.** Each step the system reads how fast the
  sensor's link turns, as gz-sim works it out, in the camera's axes: yaw,
  pitch and roll. A row is read `(v - 0.5)` readout times after the
  middle one, so it shows the scene from where the camera was pointing
  then: a yaw leans what stands upright, a pitch stretches or squeezes
  the image up and down, a roll bends it. The frame is the middle row's
  instant. Rates on the set topic are added to the link's, for a camera
  on a mount the simulation does not move. The link's turning is read
  only with a `<readout_time>`.
- **The pass** comes after every other pass on the camera, the camera's
  own noise and distortion included: the electronics come last. It is on
  only while it has something to do.
- **Light.** Gains, vignetting and noise work on the renderer's linear
  light, before the image is encoded. Compression quantizes the
  brightness as a link codes it, gamma encoded (2.2), so its steps are
  even to the eye, from the darks to the brights.
- **The noise** is hashed from the pixel, the frame's stamp (in ms), the
  channel and a key of the sensor's scoped name and the seed, each an
  integer mixed in on its own: no two cameras, frames or channels share
  it.

### Topics

- **`<sensor>/pipeline/set`**, a `gz.msgs.Param`: `readout_time`,
  `vignette`, `exposure`, `noise`, `compression`, `enabled`, and
  `white_balance_r`, `white_balance_g`, `white_balance_b`, each a number;
  and `yaw_rate`, `pitch_rate`, `roll_rate`, rad/s, added to the link's
  own. An unknown key, or a value that is not a number, is skipped with a
  warning; the rest applies.
- **`<sensor>/pipeline/state`**, a `gz.msgs.Param`, every 0.2 s of
  simulation time: the parameters; `yaw_rate`, `pitch_rate` and
  `roll_rate` as used; `attached` and `drawing`; `plugin_cameras`, how
  many cameras of gz_sensors_rosidl_buffer have the pass too.

## A pass of your own

`CameraPassClient` (`gz/sim/camera_effects/CameraPassClient.hh`, target
`gz_camera_effects::gz_camera_effects`) does what every such plugin needs:
it checks the sensor, names the camera and its topics once the sensor is
under the world, and on the render thread loads the bridge, reads the
shaders and hands the camera the pass. A plugin gives it a `Setup`:

- **Shaders.** A folder, a vertex shader and a fragment shader. The
  fragment shader may declare `uniform sampler2D RT` (the image so far),
  `uniform vec4 fx[8]` (the plugin's numbers), `aspect`, `tanHalfH` and
  `pixel`. A shader that does not compile turns the pass off, with the
  compiler's message in the log; the camera goes on.
- **`order`.** Where the pass goes among the camera's, whatever order the
  plugins load in: `kOnTheGlass` (water on the glass), then `kInTheLens`
  (glare), then the camera's own distortion and noise, then
  `kElectronics`. Lower numbers first; negative before the camera's own.
- **`pull`**, called right before each frame, fills `fx`. **`wanted`**
  says whether the next frame needs the pass at all.
- **A map**, optional: `mapWidth`, `mapHeight` and a `map` callback that
  draws two numbers a texel on the CPU. The shader reads it as
  `uniform sampler2D map`, with `uniform vec2 texel`.

The callbacks run on the render thread. Declare the client last in the
plugin's data, so it is destroyed first: its destructor waits for a
callback in progress, and none comes after. `CameraGlare.cc` is the
smallest example; `gz_lens_drops` uses a map.

The camera's own passes stay as they were when a pass of ours goes in
front of them. The camera only adds a pass at the end, so the bridge takes
them out and puts them back in order; gz-rendering's lens flare forgets
its scene when taken out, and the bridge gives it back.

## The cameras of gz_sensors_rosidl_buffer

[gz_sensors_rosidl_buffer](https://github.com/HonuRobotics/gz_sensors_rosidl_buffer)
publishes a sensor's images in ROS 2 from render cameras of its own, in
the same scene as Gazebo's, named `rosidl_buffer#<n>_<sensor>`, where
`<sensor>` is the name of Gazebo's camera of it. The client looks for them
on every scene update and puts a pass of its own on each, fed by the same
callbacks as the pass on Gazebo's camera: the plugin's images have the
effect too, a camera spawned or respawned later included. `map` is called
once per frame, whatever the cameras, and each pass gets the map it has
not had yet. When one of those cameras goes, its pass goes with it. The
state topics report `plugin_cameras`, how many have the pass.

## Cost

On an NVIDIA RTX 3080, a 1920x1080 camera at 30 Hz over FFT waves,
unthrottled: a real time factor of 2.47 with the pass off and 2.43 to 2.46
with glare on, toggled twice in one session. Off, the pass costs nothing.

The pipeline, everything on and the camera yawing under a rolling
shutter, on the same machine and a camera of the same size: 5.67 and 5.55
against 5.71 and 5.45 with it off, toggled twice in one session; no
difference above the noise. At its defaults it is off.

## Limitations

- **Nothing stands in front of the sun.** The pass has no depth, so a
  building or a hull between the camera and the sun does not stop its
  veil or its flare. Turn `flare` and `veil` down on the topic where that
  matters.
- **The sun is not drawn**, only its glare: with `flare` at 0 a camera
  looking at the sun sees the sky there.
- **Under water** the glare is as in air.
- **The ghosts** are four fixed ones, not a lens's own.
- **Compression is a look**, frame by frame: no bit rate, no delay, no
  motion between frames. Exposure and white balance are what you set:
  nothing automatic.
- **Exposure is a gain on the image already rendered** in 8 bits: it
  brings back no highlight the render clipped (a blown sky turns a flat
  grey at `-2`), and a large gain shows steps in the shadows.
- **gz-sim's `LensFlare` comes after the pipeline.** The bridge puts the
  passes in order when one of ours goes on a camera, at the first scene
  update with it; `LensFlare` finds the camera in one `PostRender` and
  adds its pass in a later one, at the end. Its flare is drawn clean over
  the noise and the compression.
- **Plain cameras, ogre2 on OpenGL only.** The GUI's view is not touched.

## Tests

```bash
colcon test --packages-select gz_camera_effects && colcon test-result --verbose
```

- **`glare_test`**, without a world: the parameters made safe; the sun in
  the image of a level camera, a turned one and a rolled one, at the edge
  and behind; no sun from nonsense; when there is something to draw.
- **`pipeline_test`**, without a world: the parameters made safe; a
  body's turning in a camera's axes, level, looking up and turned; the
  rolling shutter's skew for a yaw, a pitch and a roll, none for a global
  shutter or nonsense; when there is something to draw.
- **`camera_effects_test`**, in worlds stepped from the test. Without
  rendering: where the system says the sun is, with a first light that is
  off passed over; no sun from a light under the horizon; the set topic;
  the plugin on an IMU refused; a camera spawned at run time. Rendered
  (needs a GPU; skips without one, or fails with
  `GZ_CAMERA_EFFECTS_EXPECT_GPU` set): with the sun off the middle of the
  image both ways, the glare within 2 pixels of where the system says the
  sun is, a veil far from it, and the image unchanged with the pass
  disabled or with nothing to draw; a sun behind the camera not showing;
  the bloom next to a bright panel, with the panel's own level kept; a
  shader that does not compile leaves the image as it is; the glare on
  cameras made as gz_sensors_rosidl_buffer makes its own
  (`test/TwinCameras.cc`), at once and later, each seeing what Gazebo's
  camera sees, none on a camera of another name, and one that goes let go;
  a pass with a map drawn once (`test/MapPass.cc`) showing the map on those
  cameras too, made at once and long after.
- **The pipeline**, in the same test. Without rendering: the set topic,
  held to its ranges; a camera on a link turning at 1 rad/s yaws at
  1 rad/s, and rates on the topic add to the link's. Rendered: nothing
  drawn at the defaults; white balance and exposure scale the light by
  what they say, channel by channel; vignetting darkens a corner by its
  formula and leaves the middle; under a rolling shutter a yaw leans a
  pole each way, a pitch moves a bar up or down and a roll bends the pole,
  each by what the skew says, within a pixel; grain changes between
  frames, has no bias, is four times stronger on a grey wall than on
  black, and is not the same in red and green; compression leaves fewer
  colours, steps at the blocks' edges, and gives a black pole the colour of
  the blocks it shares with an orange wall; the pipeline comes after the
  glare when its plugin is first in the file.
- **The camera's own passes**: gz-sim's lens flare on a camera keeps
  working when a glare added at run time goes in front of it.

The pass's map on Gazebo's camera, and the order of two passes on one
camera, are tested in `gz_lens_drops`, which uses both.
