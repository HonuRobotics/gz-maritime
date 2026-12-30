# gz_lens_drops

Water drops on a camera's lens. The drops behave like water on glass, and
the camera sees through them as through small lenses. There is no fluid
simulation and no ray tracing.

**How the drops behave.** A simple physical model, stepped on simulation
time:

- **Landing.** Rain lands where the rain moves into the lens. A camera
  looking ahead in calm rain catches few drops; speed, a headwind or a
  lens tilted up bring many.
- **Sliding.** A drop stays pinned until gravity along the lens and the
  apparent wind overcome a threshold that grows with its size.
- **While sliding.** It slides down the world, not down the image, so it
  follows the camera's roll and pitch. It leaves beads and a wet trail, and
  merges with the drops in its way, keeping its water.
- **Drying.** A drop keeps its contact circle while it dries; only its
  height falls, as water on glass. Trails fade.

**How they look.** Right before the camera draws a frame, the drops are
drawn, if they changed, into a map of the height
of water on the lens. A render pass on the camera then refracts the image
through that water by Snell's law and the camera's field of view:

- each drop shows a wide, upside-down, smaller view of the scene;
- light reflected inside the water goes back into the camera's dark housing,
  which darkens the rims; where the light is totally reflected, a dim
  blurred view (15 %) is left;
- drops on the lens are out of focus as a whole;
- wet trails blur and haze the image.

What it works with:

- **Cameras:** only a plain `<sensor type="camera">`; not wide-angle,
  depth, RGBD, thermal or segmentation cameras.
- **Rendering:** the ogre2 engine with OpenGL only (no Vulkan or Metal).
- **Who sees the drops:** only the sensor's images; the GUI's view of the
  world is not affected.
- **Pass order:** the image goes through the drops first, then through
  the lens's glare (`gz_camera_effects`, if the camera has it), its
  distortion and the sensor's noise, whichever plugin is first in the
  file: the drops are on the glass, and the noise is the sensor's, on top.
- **Spawned cameras:** a camera spawned at run time works as one in the
  world file. Its topics and its pass are set up on the first step that
  finds its model under the world.

| Library | What |
|---|---|
| `gz_lens_drops_core` | The drop model (`Drops`) and the drop map (`DropMap`), with no Gazebo or rendering dependency. A static library the system and the tests link; not installed. |
| `gz-maritime-lens-drops-system` | The system, inside the camera sensor. |

The render pass and its texture are `gz_camera_effects`': the system hands
the camera its pass through `CameraPassClient`, which loads that package's
Ogre Next bridge. This package links no renderer.

## On a camera

```xml
<sensor name="camera" type="camera">
  <topic>my_boat/camera/image</topic>
  <update_rate>15</update_rate>
  <camera>...</camera>
  <plugin filename="gz-maritime-lens-drops-system"
          name="gz::sim::maritime::LensDrops">
    <rain_rate>10</rain_rate>
    <focus>0.5</focus>
  </plugin>
</sensor>
```

The parameters, their units, defaults and ranges are documented in the source, in [`LensDrops.hh`](src/systems/LensDrops.hh).

Set `GZ_LENS_DROPS_SHADER_PATH` to use other shaders than the installed ones.

## Topics

With `<sensor>` the sensor's scoped name, for example
`/world/default/model/boat/link/camera_link/sensor/camera`:

- **`<sensor>/lens_drops/set`**, a `gz.msgs.Param`, changes the values while
  the world runs, wipes the lens, or puts one drop on it.
- **`<sensor>/lens_drops/state`**, a `gz.msgs.Param`, reports the values, the
  drops on the lens, the rain and the gravity along it, and whether the pass
  is on the camera and drawing.
- **`<sensor>/lens_drops/mask`**, a `gz.msgs.Image`, with `<mask>true</mask>`
  only, marks where the drops are. It is ground truth for raindrop detection.

Their keys, and the mask's format, are in
[`LensDrops.hh`](src/systems/LensDrops.hh).

```bash
gz topic -t /world/default/model/boat/link/camera_link/sensor/camera/lens_drops/set \
  -m gz.msgs.Param \
  -p 'params { key: "rain_rate" value { type: DOUBLE double_value: 25 } }'
```

## How the drops behave

The model's numbers are named constants in
`include/gz/sim/lens_drops/Drops.hh` and `DropMap.hh`; the optics' are at
the top of `share/shaders/lens_drops_fs_330.glsl`. The model steps at a fixed 60 Hz of simulation time, so the
same seed gives the same drops whatever the world's step size.

### Landing

- Drops land as a Poisson process at `0.4 * rain_rate * exposure * (flux + 0.1)`
  drops a second; the 0.1 stands for splashes off the camera's housing.
- **The flux** is the speed at which the rain moves into the lens, over
  its fall speed of 6.5 m/s. The rain falls and drifts with the wind,
  relative to the camera's own motion.
- A lens facing up in still air gets a flux of 1. A level camera standing
  in calm rain gets 0, so only the splashes reach it.
- **Size.** A new drop's radius runs from 0.2 % to 5 % of the image height,
  most of them small: mist. Its rim wobbles a little. Mist smaller than
  half a texel of the drop map is not kept.

### Sliding

- **The push.** It is gravity along the lens times the radius squared over
  the slide radius squared, plus the apparent air along the lens. The air
  term is `(speed / 15 m/s)^2` times the radius over the slide radius.
- **The threshold.** Over 1 the drop slides, at `0.06 * sqrt(push - 1)`
  image heights a second, straight down the push.
- **Beads and trails.** Every 1.5 % to 4.5 % of the image height it slid,
  a sliding drop leaves a bead behind its tail, of 15 % to 30 % of its
  radius, and lays a wet trail from its last bead.

### Merging and drying

- **Merging.** Two drops whose centres are closer than the bigger radius
  merge. They keep their water: volumes, radius cubed, add. The merged
  drop is no bigger than 12 % of the image height.
- **Drying.** A drop keeps its contact circle and loses height as it
  dries, and is gone after `dry_time`; a bead dries with the drop it left;
  a trail fades in half the time. Merging adds the water, so mist on a
  nearly dry drop does not make it tall again.
- **Capacity.** The lens holds at most 512 drops and 512 trails; the
  oldest trail goes first.
- **Time.** A paused world keeps its drops. A world reset wipes the lens
  and starts the seed again.

### The camera's view

- **The drop map.** Two half floats a texel: water height and trail film.
  A drop's height is a spherical cap meeting the lens at the contact
  angle, scaled by how much water is left. The map is blurred by up to 4
  texels of a 360 texel high map at focus 0.
- **Refraction.** The shader takes the water's normal from the map. It
  refracts the camera ray into the flat water and out through its curved
  surface (refractive index 1.333), and projects it with the camera's
  horizontal field of view. Fresnel's share is lost into the dark housing;
  at the critical angle that is about 15 % of the light at the rim.
- **Cost.** The map is drawn on the render thread, once per camera frame
  and only when the drops changed: drying alone redraws it at most 64
  times over a dry time. A full lens of 512 drops takes about 3 ms at
  640x360. A dry lens costs nothing: the pass is off.

## Limitations

- **Image edges.** Near the image's edge a drop refracts directions outside
  the frame, which were never rendered. They are darkened a little rather
  than invented.
- **Optics left out.** No dispersion, no reflection of the outside on the
  drop's outer surface, and no light scattered inside the drop.
- **Focus** is a perceptual value, not an aperture and a focus distance.
- **Rain** is uniform: no gusts of rain and no spray from the waves.
- **The numbers are estimates.** Rates, sizes, speeds and blur are not
  calibrated against real cameras.

## Tests

```bash
colcon test --packages-select gz_lens_drops && colcon test-result --verbose
```

- **`lens_drops_core_test`** checks the drop model without a world:
  - the rate against the rain and the flux;
  - the parameters made safe, the contact angle's clamp included;
  - the limit of drops, in rain that reaches it;
  - pinning, and sliding by gravity and by air;
  - beads and trails, merging keeping the water, and drying with the
    contact circle kept;
  - a paused step, a seed repeating, clearing;
  - the same drops whatever the step size, short trails, `Add` checked,
    and drying redrawing the map rarely.
- **`drop_map_test`** checks the drop map: the cap's profile and its clamp,
  a drop's area and peak, wobbly rims, the blur keeping the water, sliding
  drops stretched, trails, the mask, a dried drop's footprint, a wide map,
  the border, and prints the time for a full lens.
- **`lens_drops_test`** runs the system in worlds that do not render,
  stepped from the test:
  - the topics, a seeded run, bad values and bad drops, paused steps, a
    reset;
  - a sensor that is not a plain camera (an IMU, an RGBD camera);
  - a camera spawned at run time;
  - gravity and rain flux for a level camera, a rolled one and one looking
    up, and a world whose gravity is not straight down;
  - rain brought by the wind, and none with `<wind>false`;
  - a moving camera, and a teleport that is no motion.
- **`lens_drops_camera_test`** renders cameras, stepped from the test. It
  needs a GPU and skips without one, or fails with
  `GZ_LENS_DROPS_EXPECT_GPU` set:
  - drops change the image, a wipe gives the dry image back, and the pass
    is off with a dry lens;
  - `<enabled>`, maps drawn only when the drops change;
  - two cameras, one with noise and distortion; a camera removed while it
    renders; a camera spawned at run time;
  - a drop centred on the horizon shows the sea above and the sky below,
    the reverse of the scene beside it; flat water off the centre turns
    no ray; the mask has its area and a frame's stamp;
  - on a camera with glare too, the image goes through the drops first,
    whichever plugin is first in the file;
  - a shader that does not compile leaves the image as it is.

  On a machine with no EGL at all, gz-rendering crashes while creating its
  render system, before the test can skip; that is upstream.
