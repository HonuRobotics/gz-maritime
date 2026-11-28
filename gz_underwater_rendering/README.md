# gz_underwater_rendering

The world's water, drawn by the renderer: every camera, and the GUI.

[`gz_underwater_camera`](../gz_underwater_camera/README.md) is the
reference: one sensor, on the CPU, exactly tested. This package does the
same per fragment on the GPU, inside Ogre's PBS shaders, so **every** ogre2
camera sees through the world's water ([`gz_water_optics`](../gz_water_optics/README.md)):
plain cameras, RGBD cameras' colour, wide-angle cameras, and the GUI's own
3D view, at full frame rate.

## Use it

Include the `underwater_optics` model in a world that has water optics:

```xml
<plugin filename="gz-maritime-water-optics-system"
        name="gz::sim::maritime::WaterOptics">
  <jerlov>3C</jerlov>
</plugin>
...
<include>
  <uri>model://underwater_optics</uri>
</include>
```

The model is an invisible visual carrying the plugin, so it loads wherever
the world is rendered: in the server's sensors and in every GUI. Cameras
above the water see as in air, but for the lamps, which cast no shadows
while the water is drawn (see the lamps below).

### Quality and speed

The plugin takes a `<quality>`: `low`, `medium` (the default) or `high`.

| | low | medium | high |
|---|---|---|---|
| Steps in each lamp's beam | 8 | 12 | 16 |
| Marine snow drawn out to | 1.5 m | 3 m | 3 m |
| Steps in the light shafts' march | 6 | 10 | 16 |
| Lamps used (the first by name) | 2 | 4 | 4 |

The `underwater_optics` model has no `<quality>`, so it is medium. For
another, put the plugin on a visual of your own instead of including the
model:

```xml
<model name="underwater_optics">
  <static>true</static>
  <link name="link">
    <visual name="underwater_optics">
      <geometry><box><size>0.001 0.001 0.001</size></box></geometry>
      <transparency>1</transparency>
      <cast_shadows>false</cast_shadows>
      <plugin filename="gz-maritime-underwater-rendering-system"
              name="gz::sim::maritime::UnderwaterRendering">
        <quality>low</quality>
      </plugin>
    </visual>
  </link>
</model>
```

What it costs, a 1920x1080 camera at a wreck at medium quality: on an
Intel Iris Xe, nothing measurable for the water and the caustics, about
3 ms a frame for two lamps' beams, 4 to 12 ms for marine snow (more with
the lamps on and the denser it is); on an NVIDIA RTX 4090 Laptop, about
1 ms for everything. Lamps that are off, and snow at 0, cost nothing. At
low quality the snow costs the Intel 1 to 4 ms. Light shafts: on an
NVIDIA RTX 3080, a 1920x1080 camera at 30 Hz 4 m deep under FFT waves runs
at the same real time factor with them as without (2.02 and 2.03,
unthrottled, 4 ms steps, the same session, toggled twice). Silt: in such a
scene, alternating four times in one session, the factor is 3.31 with no
cloud and 3.31 with eight in view (3.29 to 3.33 and 3.30 to 3.32); eight
clouds of 1.5 m in view take that GPU 0.13 ms a 1920x1080 frame. At
Sand Island with two 1920x1080 cameras (30 and 20 Hz), 1.22 with the silt
system and three bubble streams, 1.18 without. The waterline: a camera
at the surface, 2.14 without a port and 2.10 with one of 0.12 m, then 2.10
and 2.09 again. The air: a camera over the water, 2.29 in clear air, 2.24 in
fog of 200 m, 2.23 with 50 mm/h of rain as well, then 2.25 and 2.22 again.

With it, a reference underwater camera (`gz_underwater_camera`) in the same
world applies only its own response: the renderer has already drawn the
water.

To turn it off and on while running, publish a `gz.msgs.Boolean` on
`/world/<world>/underwater_rendering/enable`; to start with it off, set
`<enabled>false</enabled>` in the plugin (default true). Off, or with its
model removed, the renderer draws nothing and the reference cameras draw the
water again.

## What it computes

For each fragment Ogre's PBS shader has shaded, on its final linear
colour, the same model as the reference camera:

```
lit = J exp(−K_d z_object)
I   = lit exp(−β^D w) + B∞(z_camera) (1 − exp(−β^B w))
```

with w the range through the water, up to the surface for a climbing ray.
The fragment's range and world position come from its view-space position;
the camera's pose and the water come in the pass buffer.

## The vehicle's lamps

At depth, at night or in murky water, the vehicle's own lights are the only
light. A spot or point light whose own name (after the model and link
that scope it) contains `lamp`, in any case, is a lamp, up to four (two
at `<quality>low`), the first by name; other lights are lit by Ogre as in air, with no beam, so a
harbour light on a pier stays as it is. A lamp:

- **It lights as Ogre would**: Ogre's default BRDF, diffuse and specular
  (metal included), with Ogre's attenuation, spot cone and range fade, so in
  air, or seen by a camera above the water, a lamp looks as any other light,
  but for its shadows: a lamp casts none while the renderer draws the water,
  in air too.
- **Its light fades both ways**: from the lamp to what it lights, and from
  there to the camera, `exp(−β^D (d_lamp + r))`.
- **Its beam**: the light the water scatters back to the camera inside the
  lamp's cone, ray-marched along each view ray (single scatter,
  Henyey–Greenstein phase function, g = 0.9). Each lamp is marched only
  over the part of the view ray it lights (inside its range and its cone),
  in 8, 12 or 16 steps by `<quality>`, spaced densely at the near end,
  over as far as light
  survives; a ray that misses the cone costs nothing.

Lamps are ordinary SDF lights, on the vehicle or in the world:

```xml
<light type="spot" name="lamp">
  <pose>0.3 0.2 0 0 0 0</pose>
  <direction>1 0 -0.1</direction>
  <diffuse>1 0.95 0.85 1</diffuse>
  <intensity>40</intensity>
  <attenuation><range>40</range><quadratic>0.02</quadratic></attenuation>
  <spot><inner_angle>0.5</inner_angle><outer_angle>1.0</outer_angle><falloff>1</falloff></spot>
  <cast_shadows>false</cast_shadows>
</light>
```

Set the world's `<daylight>` to 0 for night: then only the lamps light the
water.

The beams are the costliest part of the shader, and they are marched for
every lamp. A lamp that gives no light (its `<intensity>` times pi times its
brightest diffuse channel under 0.01) is left out, and with every lamp out
the lamp code is not compiled into the shaders at all. So to switch a lamp
off, set its intensity to 0: it then costs nothing.

## Caustics, light shafts, silt, marine snow and the surface from below

- **Caustics**: on what faces up under waves, a moving pattern of light
  focused by the surface, its contrast fading with depth as `exp(−K_d z)`.
  Its strength is the water's `<caustics>`, off by default, scaled by how
  high the waves are: the significant height at 64 points around the
  cameras, smoothed over 0.5 s, from the water optics sampler's surface, so
  the GUI, whose wave field has no engine of its own, shows them too. None
  on flat water. The pattern's phases are wrapped on the CPU in double, so
  it moves on smoothly however long the simulation runs.
- **Light shafts**: the water's `<light_shafts>`, off by default, scaled
  by the waves' height like the caustics. The waves focus the sunlight, so
  the veil is brighter along some sun rays than others: along each view ray
  the shader averages the caustic pattern where each point's sun ray crossed
  the surface, less the pattern's mean, with a weight that falls off over
  6 m, and scales the veil by it; they are brighter looking towards the
  sun. The sun is the scene's first directional light that is on, bent at
  the surface by Snell's law; shafts are the sun's, so there are none
  without one, or with it below the horizon (they come in over its first 6
  degrees above it). An effect for the eye, not a radiometric model: the
  veil with its shafts is never below zero, so where the shafts are stronger
  than the veil built so far (clear water, or towards the sun) they add
  light on the whole (`effects_test` holds the mean brightness between 0.9
  and 1.3 of the same view without them). The march starts at an offset of
  each pixel's own, another in each frame, so its few steps show as grain,
  not bands, and the grain does not stand still on the image. The surface
  seen from below draws the same shafts in `gz_waves_rendering`'s shader:
  the plugin tells it the sun, the strength and the steps of each frame
  (`SetDrawnShafts`, `gz_water_optics`), so the two agree whatever the
  cameras' rate.
- **Silt**: the clouds the world's silt system keeps (`gz_water_optics`,
  the `Silt` component: at most 8 Gaussian balls of murk). Along a view
  ray a cloud's murk is a Gaussian in the distance, so the murk between
  the camera and a fragment has a closed form, two error functions a
  cloud, with no march: a cloud behind a thing does not hide it. The murk
  hides what is behind it and shows the sediment's colour, lit by the
  daylight at the camera's depth, through the water in front of the cloud:
  faded by it and under its veil, so a far cloud is lost in the veil. Not
  lit by the lamps, and not drawn on particles or on the surface seen from
  below.
- **Bubbles**: the `bubble_stream` model, a particle emitter with a
  bubble's texture rising from a point; particles are drawn through the
  water by the unlit pieces. Nothing new in the shaders.
- **Marine snow**: the water's `<marine_snow>` is the fraction of 25 cm
  cells near the camera holding a speck. Specks are fixed in the world
  (hashed per cell, found by walking the cells each view ray crosses, up to
  3 m, as far as the first speck the ray touches), lit by the lamps and
  faintly by the daylight.
- **The surface from below**: `gz_waves_rendering`'s water surface is
  two-sided and, seen from below (the view ray along the surface's up
  normal, so a crest above a camera on a boat is still seen from above),
  shows Snell's window: the sky through a
  cone of 48.6 degrees about the vertical, refracted, and the water's mirror
  outside it. With this package in the world the surface is seen through
  the water like everything else: the mirror shows the water's own colour,
  the sky dims with the `<daylight>`, and far away the surface fades into
  the veil. The surface casts no shadow, so the sun reaches the seabed, and
  the caustics, under it.
- **Open water**: a camera under water that looks at nothing sees the
  water's colour, not the sky or the scene's background. A black box around
  the world (100 km wide, from 100 m above the water to 12 km below) is
  drawn behind everything, at the far plane and after the sky; through the
  water it is the veil. Bounding box, segmentation and thermal cameras do not see it:
  it is hidden while they render. It is drawn after the opaque items, so the pixels
  they cover are not shaded twice. Cameras above the water, depth images, lidars and
  segmentation do not see it.

## How it works

- **Shader pieces** (`share/hlms/Underwater`): the water in the pass
  buffer (`custom_passBuffer_underwater`) and the model at the end of the
  pixel shader (`custom_ps_posExecution_underwater`), switched on per pass
  by the `gz_underwater` property; never in shadow-caster or depth-only
  passes, nor on gz-rendering's solid colours (segmentation keeps its exact
  labels).
- **Unlit shaders** (`share/hlms/UnderwaterUnlit`): a smaller block in the
  unlit pass buffer and the fade and the veil at the end of the unlit pixel
  shader. Those shaders have no world position, so the vertex shader works
  out the ray from the camera from the clip-space position, and they do
  not say whether the image keeps linear light, so the listener does.
  gz-rendering 10 gives the unlit shaders no composite pieces of its own,
  so these are the only ones; a gz-rendering that does is not handled, and
  unlit is then drawn as in air, with a warning. Both listeners derive from
  one that wraps gz-rendering's and forwards what they do not change.
- **Chained, not replaced.** gz-rendering's own composite pieces
  (`Hlms/Gz/Pbs`) are read at run time and copied with one more
  `@insertpiece` each; gz-rendering's Hlms listener is called first and the
  water appended after it.
- **Lamps.** The shader lights with them itself, so they, and only they,
  are hidden from Ogre's own lighting while the water is drawn (and given
  back when it is not). The set is rebuilt each frame from gz-rendering's
  lights, so a lamp removed with its vehicle is simply gone. Turning Ogre's
  Forward+ off instead would change the pass buffer's layout under the
  listener's data; hiding the lamps does not. Hidden for every camera, they
  are lit in the shader for every camera too, the same as Ogre lights them
  in air: the hiding shows only under water.
- **An Ogre bridge** (`libunderwater-ogre2-bridge.so`), loaded with dlopen,
  as `gz_waves_rendering` does: linking gz-rendering's ogre2 library into a
  plugin stops gz-rendering loading its engine. Its C interface and the
  water it takes are in `src/systems/UnderwaterOgre2Bridge.hh`, with a
  version the plugin checks first. It finds the Ogre Next headers with
  `gz_find_ogre_next()`, from `gz_waves_rendering`.
- **The world's mark** names the plugin's entity, so it no longer holds
  once that entity is gone: removing the model leaves no plugin to take it
  off. The plugin, going, tells the bridge to draw nothing; it cannot
  uninstall from outside the render thread, so the bridge stays, idle, until
  a plugin sets the water again.

## The air: fog and rain

The world's air (`gz_atmosphere`: a visibility, the fog's colour and the
rain) is drawn here too, for cameras above the water, in the same pieces:

- **Fog**: a fragment fades to the fog's colour over its range,
  `colour e^(-σd) + fog (1 - e^(-σd))`, σ the air's extinction. A fragment
  under the water seen from above takes the whole range as air.
- **Rain**: streaks on three shells around the camera, 1.5, 4.5 and 13.5 m
  away, each a grid round the camera (4 cm columns) and up the shell
  (0.6 m rows) falling at 8 m/s; a cell holds a streak with the chance the
  air gives. A shell behind the fragment shows nothing, so a near thing
  hides the rain behind it. Lit like the fog.
- **The water's surface** draws the same fog and streaks in
  `gz_waves_rendering`'s shader, and fades what it reflects to the fog as
  if it were 800 m off.

In clear, dry air, without lamps, a fragment above the water is left
exactly as Ogre shaded it.

## The waterline

A real camera is not a point: it looks through a port, and at the surface
the water cuts across it. With `<port_radius>` (m, 0 to 0.5, default 0: no
port) in the plugin, or a `gz.msgs.Double` on
`/world/<world>/underwater_rendering/port_radius`, every camera is drawn
behind a port of that radius. Each pixel's view ray leaves the port at its
own point; where that point is under the surface the pixel sees through
water, and where it is above, through air. The surface there is a plane
through the wave over the camera, at the wave's slope (from 5 cm either
side, asked only within reach of the surface). A camera farther from the
surface than the port's radius has all of it on one side, and is drawn as
without one.

Three parts make it:

- the PBS pieces decide water or air per pixel, with a quarter of the
  radius taken as under water;
- the water surface's shader (`gz_waves_rendering`) leaves out the surface
  inside 0.8 of the port's radius (it reads the radius from the
  `UnderwaterPort` component the plugin keeps on the world, beside its
  mark), so the camera sees past the surface it sits in;
- the backdrop, behind everything, goes by the ray alone for a camera at
  the surface: water for a ray going down, clear for one that climbs.

The margins are there because the surface drawn and the surface the
optics' sampler gives can differ by a few centimetres: with them, what
shows along the line is then a thin band of the surface seen from above,
never the seabed as if in air.

## Limits

- **The air** is drawn only while this renderer draws the water (the
  world needs its water optics and the `underwater_optics` model), on what
  PBS shades and on the water's surface: a world's `<sky>` is not fogged
  (a site's sky dome, a model, is), nor are particles. The streaks fall
  straight down, whatever the wind, and wet nothing.
- **The waterline** is for a calm sea: waves smaller than the port. The
  line is straight (a plane), with no meniscus, and the two halves are not
  magnified differently as a flat port would. Where a site shelters the
  drawn sea and the wave field does not know it, the line follows the wave
  field and a band of the drawn surface, or of what is under it, shows
  along it. Depth, segmentation and thermal cameras still see the surface
  inside the port. Particles are drawn by the camera's own height.

- **What PBS and the unlit shaders shade**, and the water surface (in its
  own shader). Terrain (heightmaps) is drawn as in air.
- **Unlit materials** (a particle emitter's particles; gz-rendering draws
  markers, lines and the grid with PBS) keep their own colour, faded over
  the range, with the veil: no daylight fades them and no lamp lights them.
  The lamps' beams and marine snow in front of them are not drawn.
- **An orthographic camera** (the GUI's orthographic view) is drawn as in
  air, with no backdrop: the model's ranges do not fit it. The lamps, hidden
  from Ogre while the water is drawn, are dark in it.
- **Depth below the wave over the camera.** As in the reference camera,
  the water's surface is a flat level for each camera: the still level
  plus the wave over the camera, which the renderer asks the plugin's water
  optics sampler for in each pass, for any number of cameras and in the GUI
  too (the sampler builds its own wave engine from the recipe), at the
  instant of the frame being drawn. The wave over each thing in view is not
  followed. That engine goes to the frame's exact time, while the reference
  camera on the server reads the source's engine as last updated: on an FFT
  sea at the default 30 Hz the two surfaces can be up to 7 cm apart, so a
  camera within a few centimetres of the surface can be under water in one
  and not in the other. With Gerstner waves, or `<update_rate>` 0, they
  agree.
- **Lamps**: lights named `lamp` only, up to four, two at `<quality>low`
  (the others are lit by Ogre, with a warning); lit by Ogre's default BRDF without clear coat, and
  with no shadows, in air too; their beams show only where something is
  drawn behind them (the open water's background is not shaded). The
  reference camera has no lamps. A light that is not a lamp is lit by Ogre
  and, under water, fades with the daylight: by its depth, not over its own
  distance, so a torch 20 m down is much dimmer than a lamp there.
- **ogre2 and GLSL only** (the pieces use GLSL's `fract`).
- **Caustics** are a procedural pattern scaled by the wave height, not
  traced from the actual surface; the snow does not drift.
- **ogre2 only, and gz-rendering 10.** The bridge chains its pieces into
  the pieces that define Ogre's hooks, in a copy kept in memory. With
  another render engine, its own pieces missing, a bridge of another
  version, or gz-rendering's pieces not as expected (a hook defined twice,
  or defined by code it cannot extend), it does not install, the world is
  not marked, and the reference camera draws the water. Another
  gz-rendering major version does not build.

## Tests

```bash
colcon test --packages-select gz_underwater_rendering
```

`lamps_test`, rendered: at night, 20 m down, a plate lit by a lamp against
its clear-water colour faded both ways (worst 1 step); the beam along the
centre row against a single-scatter integration in the test (within 2 % of
its peak in IB, 3C and 7C water); clear water carrying the beam farther and
murky water keeping it nearer the lamp; and the same scene with the light
named `torch`, not a lamp: Ogre lights the plate exactly as the lamp does
(to 3 %; it is the same to the 8-bit step), and no beam. It waits for the
water optics to publish each new water, not a fixed time, and skips
without a GPU.

`effects_test`, rendered: in fog of 100 m, black plates 10 m and 50 m away fading to the fog's colour as Koschmieder's law says (to 0.02), black again in clear air, rain streaks that move and stop with the rain, and a camera under water seeing neither; the waterline with a port of 0.1 m, a camera at the surface seeing a red wall above the line as a camera in the air does and a green wall below it as a camera under water does (to 0.03), the line at the horizon (to 4 rows of 120) and, 3 cm up, 38 rows lower (to 8), none without a port or with a radius of -1; light shafts in open water, ahead and looking up, moving, off at 0 and on flat water, the view between 0.9 and 1.3 times as bright as without; a silt cloud in front of a white plate hiding it and showing the sediment's colour to 0.05, a cloud behind the plate changing nothing, the plate back once the silt has settled; through a cloud that stays as it is put, each channel what its integral says to 0.015 (murk 1 through its middle, 1/2 from inside it, none two radii to the side), and in water with 3 m of visibility a cloud 2 m ahead what its formula says, the same cloud 15 m ahead lost in the veil; caustics' contrast at 8 m against 3 m deep is
`exp(−K_d · 5)` within 10 % (time-averaged), the pattern a second later
another pattern, none on flat water, none without `<caustics>`; the
surface drawn above the seabed not darkening it (caustics off, to the
rounding); open water the veil, for a camera and an RGBD camera, without
a sky and with one; marine snow
specks fixed frame to frame, none once the snow is off, the depth image
unchanged; at night with the lamps off, nothing to see. Under a wave of
0.5 m, a camera 0.15 m above the still water is under water in 34 of 80
frames (two periods; 32 expected) and one 0.15 m below it in 46 (48), and
the higher one never while the lower is in air. A camera at the still
level, away from the origin, checked frame by frame against the depth
below the wave at its own place and instant, which the test follows with
a sampler of its own: 76 frames clear of the surface, none wrong. A
particle emitter's particles 2 m away, in water that fades and veils:
0.3095 in linear light for 0.3092 from the formula and their colour in
air; and as in air once the renderer's model is removed.

`snell_test`, rendered: Snell's window's half-angle 48.5 degrees (Snell's
law: 48.6), from 5 m below near-flat water; a camera above the still water
in a 1 m sea seeing the crests higher than itself from above, from 4 s
on, once the surface has settled; a camera 2 m above a rippled sea seeing
none of it from below, out to the horizon.

`effects_test` also: a slow camera beside a fast one, each slow frame
the fast one's of the same instant, under Gerstner waves and on an FFT sea;
`<quality>` low and
high close to medium, an unknown
value the medium image, and medium when named the same image too; light
shafts from the sun with a moon before it that is off, and none with the
sun itself off; a lidar's scan, a thermal image and a bounding box
camera's boxes the same with the GPU path and without (the backdrop is
hidden from those cameras). `lamp_edges_test` also: four lamps at
`<quality>low`, which lights two in the shader, each plate lit. The
rendered tests skip without a GPU, step the world themselves and take a
transport partition with their process id. `bridge_pieces_test` also: the
caustics' phase wrapped without a jump, to a million seconds; the archive
that keeps the chained copies, as Ogre reads it; and gz-rendering's own
pieces known by their folder.

`orthographic_test`, rendered, the bridge driven through its C interface
without Gazebo: a perspective camera sees a box through the water as the
model has it, an orthographic one beside it as in air.

`lamp_edges_test`, rendered, in a process of its own: five lamps, one past
the limit, which Ogre lights as in air, and four that light nothing in view
(one whose range lies wholly behind the camera, three aimed behind it) and
draw no beam; a lamp on a vehicle removed while the world runs, its light
and beam gone, then the world shut down; the renderer's model removed, and
the lamp given back to Ogre, which lights the plate with it.

`lamp_air_test`, rendered, in a process of its own: a camera above the
water and a lamp lighting a metal plate and a glossy one, with and without
the GPU path: the same image, to the 8-bit step, specular included.

`underwater_rendering_test`, rendered (needs a GPU): the same scene without
and with the GPU path, in one process. The GPU image against the reference
camera's: mean difference 0.01 of an 8-bit step, 99th percentile 1 (the
criterion is 1 and 3). Depth images byte for byte the same; a camera above
the water byte for byte the same; segmentation labels byte for byte the
same; the reference camera passing its image through.
`underwater_rendering_fallback_test`, `underwater_rendering_version_test`
and `underwater_rendering_no_bridge_test`,
each in a process of its own: with the pieces missing, a bridge of
another version found first, or a bridge that cannot be loaded, nothing is
installed and the reference camera
draws the water, as without the GPU path.
`underwater_rendering_state_test`, in a process of its own without a scene
broadcaster, as a GUI: a world with no water optics of its own, and the
test answering the world's state service. The water of the state is drawn,
the same image as in a world that has it; while the service fails nothing
is drawn and it is asked again, a second apart, until the state comes.
`underwater_rendering_runtime_test`, in a process of its own: `<enabled>`
false from the start; turned off on its topic, then on again; its model
removed; the next world after that removal, installed again in its own
Ogre; the model removed and added again four times, drawn once. Off and
removed look as without the GPU path. These skip without a GPU; each takes
a transport partition with its process id and steps the world itself.
Without a GPU: `bridge_pieces_test`, the bridge's reading of the pieces
and each case it refuses, and `world_mark_test`, which plugin instance the
world's mark names.
