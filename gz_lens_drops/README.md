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
    <exposure>1</exposure>
    <focus>0.5</focus>
    <dry_time>20</dry_time>
    <contact_angle>0.96</contact_angle>
    <slide_radius>0.03</slide_radius>
    <map_scale>0.5</map_scale>
    <enabled>true</enabled>
    <wind>true</wind>
    <mask>false</mask>
    <seed>1</seed>
  </plugin>
</sensor>
```

| Element | Default | Range | What |
|---|---|---|---|
| `<rain_rate>` | the world's | 0 to 1000 mm/h | Rain. Without the element the lens is rained on as the world is: the rain of its atmosphere (`gz_atmosphere`), followed as it changes, or none in a world without one. |
| `<spray_height>` | 0 | 0 to 10 m | How close to the water the lens must be for spray to reach it. 0: the sea is not watched, and neither spray nor a wave over the lens happens by itself. |
| `<spray_speed>` | 1.5 | 0.1 to 20 m/s | The speed the lens and the water close at that throws a full splash; from half of it, the first drops. |
| `<salinity>` | 1 | 0 to 1 | How salty the water of the spray and the waves is: 1 is sea water, 0 fresh. |
| `<water_level>` | 0 | m | World z of the still water, under the waves. |
| `<fog>` | 0 | 0 to 1 | How fogged the port ends up: condensation inside the housing. |
| `<fog_time>` | 20 | 0.1 to 3600 s | How long the fog takes to form or clear: 1 - 1/e of the way in this time. |
| `<fouling>` | 0 | 0 to 1 | How much of the port growth covers at the start. |
| `<fouling_rate>` | 0 | 0 to 3600 /h | How fast growth covers the port, in ports per hour of simulation time: 0.01 covers it in about four days. |
| `<exposure>` | 1 | 0 to 1 | How open the lens is to the rain: less behind a hood. |
| `<focus>` | 0.5 | 0 to 1 | 0 for drops on the lens itself, out of focus; 1 for drops on a window some way ahead, sharp. |
| `<dry_time>` | 20 | 0.1 to 3600 s | How long a drop lasts; a trail lasts half that. |
| `<contact_angle>` | 0.96 | 0.17 to 1.571 rad | How water sits on the lens: 0.96 (55 degrees) is plain glass; a hydrophobic coating is higher. A height map cannot hold a drop past 90 degrees, so a larger value is clamped to pi/2, with a warning. |
| `<slide_radius>` | 0.03 | 0.005 to 0.2 | Radius, in image heights, of a drop that gravity alone along the lens just moves. Smaller on a hydrophobic coating. |
| `<map_scale>` | 0.5 | 0.125 to 1 | Size of the drop map over the image's size. |
| `<enabled>` | true | | Draw the drops. False keeps the model running but turns the render pass off. |
| `<wind>` | true | | Take the world's wind (`gz_wind`). |
| `<mask>` | false | | Publish the drop mask. |
| `<seed>` | 1 | | The same seed gives the same drops; 0 draws one and logs it. Two cameras with one seed differ: the seed is mixed with the camera's name. |

Values out of range are clamped. Set `GZ_LENS_DROPS_SHADER_PATH` to use
other shaders than the installed ones.

## Topics

With `<sensor>` the sensor's scoped name, for example
`/world/default/model/boat/link/camera_link/sensor/camera`:

- **`<sensor>/lens_drops/set`**, a `gz.msgs.Param`:
  - `enabled`, `rain_rate`, `exposure`, `focus`, `dry_time`,
    `contact_angle` and `slide_radius`, each a number (a double, an integer
    or a boolean);
  - `clear`: non-zero wipes the lens, trails, salt and all;
  - `fog`, `fog_time` and `fouling_rate`, as the elements; `fouling`
    sets how much growth is on the port now: 0 cleans it;
  - `splash`: spray by hand, 0 to 1 of a full splash (48 drops);
  - `flood`: non-zero is a wave over the lens;
  - `add_x`, `add_y` and `add_radius`, together, put one still drop on the
    lens: x and y from the image's top left, in [0, 1] of its width and
    height, the radius in (0, 0.12] image heights. A drop out of range, or
    on a full lens, is refused; the 1st, 10th, 100th... refusal warns,
    with the count so far.

  An unknown key, or a value that is not a finite number, is skipped with a
  warning; the rest of the message still applies.
- **`<sensor>/lens_drops/state`**, a `gz.msgs.Param`, every 0.2 s of
  simulation time:
  - the parameters above;
  - `count`, drops on the lens, and `sliding`, how many of them slide;
  - `stains`, the salt stains on the lens; `sheet`, the sheet of water a
    wave left, 1 down to 0; `under`, whether the lens is under the water
    (with a `<spray_height>` only);
  - `rain_from_world`, true while the rain rate is the world's;
  - `fog` and `fouling`, the films on the port now, each 0 to 1;
  - `covered`, the share of the drop map with water;
  - `flux`, the rain flux factor: 1 is a lens facing up in still air;
  - `gravity_x` and `gravity_y`, gravity along the lens, in g, to the
    image's right and down it;
  - `enabled`, and `draws`, how many maps were drawn so far;
  - `attached`, true once the render pass is on the camera, also if its
    shader then fails (the log says so);
  - `drawing`, whether the pass was on for the last frame: off with a dry
    lens or `enabled` false;
  - `plugin_cameras`, how many cameras of gz_sensors_rosidl_buffer have the
    pass too (see `gz_camera_effects`' README).
- **`<sensor>/lens_drops/mask`**, with `<mask>true</mask>` only: a
  `gz.msgs.Image`, `L_INT8`, at the drop map's size. It is 255 where a drop
  is and 0 elsewhere. It is published once per frame the camera draws the
  drops, while someone subscribes, stamped as that frame. It is ground truth for
  raindrop detection.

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
- **Capacity.** The lens holds at most 512 drops, 512 trails and 256
  salt stains; the oldest trail or stain goes first.
- **Time.** A paused world keeps its drops. A world reset wipes the lens
  and starts the seed again.

### Sea water: spray, a wave, and salt

- **Watching the sea.** With a `<spray_height>` the system asks, every
  step, how high the lens is over the water there: the still
  `<water_level>` and the world's wave field over it (`gz_waves`' drawn
  surface; flat without a wave system). Without one it asks nothing.
- **Spray.** Within the spray height of the water, an approach faster
  than half the `<spray_speed>` is followed. When it ends, with the lens
  at the water (a fifth of the spray height) or the closing easing off, a
  splash is thrown: up to 48 drops all over the lens, small ones the most,
  by the square of the fastest closing over the spray speed. One approach
  throws one splash, and two are at least 0.4 s apart.
- **A wave over the lens.** While the lens is under the water nothing is
  added (`gz_underwater_rendering` draws the water). When it comes out,
  everything that was on it is gone, a sheet of water covers it and drains
  in 1.5 s, and 40 beads are left, which slide and dry like any drop.
- **Salt.** A drop of spray or a bead carries salt, by the `<salinity>`
  and its water. Sliding, shedding beads and merging keep the salt. A
  drop that dries leaves it as a stain the size of its contact circle,
  most of it in a ring at the rim, as a drying drop does. A stain blurs
  and whitens what is behind it. A drop that lands on a stain takes the
  salt up again, so rain washes a lens slowly, a wave at once, and
  `clear` wipes it.
- **Step size.** Like the drops, none of this depends on the world's
  step: the sheet drains by its exact decay, and the watcher smooths the
  closing speed over 50 ms whatever the step.

### Films on the port: fog and growth

- **Fog** is condensation inside the housing. It moves towards `<fog>`
  with the time constant `<fog_time>`, forming and clearing alike, by the
  exact relaxation over each step. A wiper does not reach it.
- **Growth** is what a port collects over a long mission: slime and
  algae. It builds up at `<fouling_rate>`, stays when the rate goes, and
  goes only when the port is cleaned (`fouling` 0 on the set topic).
- **How they look** is the shader's, with no map: each film is a level,
  and covers the port in patches that come from the rim inwards (smooth
  noise placed by the camera's seed and name) and go the way they came.
  Fog turns what is behind it soft and grey; growth turns it darker and
  green-brown, thicker in places. With either on the port the pass is on,
  dry lens or not.

### The camera's view

- **The salt** is the pass's byte map (`gz_camera_effects`), a byte a
  texel, uploaded only when a stain comes or goes: rain alone costs what
  it did without it.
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
  640x360. A dry lens costs nothing: the pass is off. On an NVIDIA RTX 3080 with a
  1920x1080 camera at 30 Hz over FFT waves, unthrottled, the real time
  factor is 2.3 with a dry lens and 1.4 at 25 and at 100 mm/h, the same
  as before the salt, the spray and the watcher were added (measured
  against that build in the same sessions); watching the sea changes none
  of the three. A fogged or grown-over port costs about 3 % (2.39 clear,
  2.32 with either or both).

## Limitations

- **Image edges.** Near the image's edge a drop refracts directions outside
  the frame, which were never rendered. They are darkened a little rather
  than invented.
- **Optics left out.** No dispersion, no reflection of the outside on the
  drop's outer surface, and no light scattered inside the drop.
- **Focus** is a perceptual value, not an aperture and a focus distance.
- **Rain** is uniform: no gusts of rain.
- **Spray** comes from the lens's own motion against the water, not from
  the wind over the waves or the hull's wake, and lands all over the lens,
  whichever way it faces. The sheet a wave leaves is a uniform film: it
  does not run down the lens.
- **Fog and growth** are levels, not physics: nothing makes the port fog
  when it goes into cold water, and growth does not depend on light,
  depth or the season. Their patches do not move. The mask does not mark
  them.
- **Salt** does not build up from fresh rain, and a sliding drop takes up
  only the stains it lands on, not those it slides over.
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
- **`lens_sea_test`** checks sea water on the lens without a world: a
  splash's drops and their salt, a full lens, salt kept through sliding
  and merging, a dried drop's stain and a drop taking it up, never more
  than 256 stains through an hour of spray, a wave's sheet draining the
  same in steps from 1 ms to 0.5 s and redrawing the map no more than 32
  times, the stain's ring in the map, drawn again only for other stains,
  and the watcher: a flood as the lens comes out, spray by the closing
  speed, the same events in steps from 0.5 ms to 20 ms.
- **`lens_film_test`** checks the films without a world: the parameters
  made safe, nothing by default, fog forming and clearing by its time
  constant and all the way, growth building up, staying and being
  cleaned, and the same films in steps from 0.1 ms to 10 s.
- **`lens_drops_test`** runs the system in worlds that do not render,
  stepped from the test:
  - the topics, a seeded run, bad values and bad drops, paused steps, a
    reset;
  - a sensor that is not a plain camera (an IMU, an RGBD camera);
  - a camera spawned at run time;
  - gravity and rain flux for a level camera, a rolled one and one looking
    up, and a world whose gravity is not straight down;
  - rain brought by the wind, and none with `<wind>false`;
  - a moving camera, and a teleport that is no motion;
  - under a wave: a lens awash flooded each period, one sprayed but never
    covered that keeps the salt, one out of reach and one not watching
    the sea left dry; `splash`, `flood` and `clear` on the set topic;
  - the world's rain for a lens with none of its own, followed as it
    changes, until one is set on the lens;
  - fog and growth on the set topic and in the state.
- **`lens_drops_camera_test`** renders cameras, stepped from the test. It
  needs a GPU and skips without one, or fails with
  `GZ_LENS_DROPS_EXPECT_GPU` set:
  - drops change the image, a wipe gives the dry image back, and the pass
    is off with a dry lens;
  - `<enabled>`, maps drawn only when the drops change;
  - a fogged port has under 0.6 of the contrast and is not darker, a
    grown-over one is darker and greener, each with the pass on, and with
    both gone the dry image is back and the pass off;
  - spray that dries leaves salt that shows, whiter, with the pass still
    on; a wave washes it off and a wipe gives the dry image back;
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
