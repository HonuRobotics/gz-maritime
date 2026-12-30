# Sonar sensors

Imaging, profiling and sidescan sonar share one engine, configured by the shape of each sonar's fan. Gazebo renders the surfaces the sonar sees, and the sonar equation turns each into echo power.

The model is incoherent: echoes add as power, without phase, and speckle is applied afterward as a random multiplier. Sound travels in straight paths at one speed, multipath is not modeled yet, and the model has not been checked against recordings from the real devices. These and the other limits are under [Known limits](#known-limits).

The parameters, attributes, messages and topics are in the [Sonar reference](../reference/plugins/sonar.md). The use cases, the theory in detail, the implementation and testing are in [Sonar simulation design](../design/sonar.md). What a sonar costs, where the time goes, and how to keep it in budget are under [Sonar performance](#sonar-performance). Contributors can run the engine on its own with [Render a ping without Gazebo](../how-to/sensors/render-a-ping.md).

## What the model computes

The engine is an **incoherent sonar-equation model on rendered geometry**: Gazebo renders the surfaces the sonar sees, and the sonar equation turns each into echo power, added without phase.

For each beam and range sample the echo power from every surface patch the beam sees is summed, using the sonar equation: two-way spherical spreading, Francois–Garrison absorption, the patch's backscatter strength times the area the beam ensonifies, and the two-way beam pattern. Backscatter follows Lambert's law (μ cos² of the incidence angle) plus a Gaussian specular lobe near normal incidence. Phases are never computed, so the model is incoherent: the interference between scatterers is applied afterward as speckle, an exponentially distributed multiplier on intensity.

The engine follows the terms of the active sonar equation, received level = source level − 2 TL + BS + 10 log A, weighted by the beam pattern, in six components:

| Component | Sonar-equation term | What we model |
|---|---|---|
| Geometry | Which surfaces the sonar sees, at what range and incidence | Rays sampled from depth and segmentation cameras; the first hit only, which gives shadows |
| Transmission loss | 2 TL | Straight paths, one sound speed, two-way spherical spreading and Francois–Garrison absorption |
| Backscatter | BS + 10 log A | Lambert's law plus a specular lobe, per surface, times the area each ray covers |
| Sonar | Source level, directivity and range resolution | The two-way beam pattern with its sidelobes and vertical taper, the beams, the pulse length and range samples |
| Fluctuations | The statistics of the received level | Speckle as an exponentially distributed multiplier, and a noise floor |
| Output | What the sonar plugin publishes, as the device would | Time-varied gain and gain, then 8-bit or dB levels in a `SonarImage` message, or bottom-detected soundings in a `SonarDetections` message |

## What each sonar returns

![Imaging, profiling and sidescan sonar: the same engine with different fan geometry](../design/images/sonar_types.png)

Three types of sonar: the same engine, with different geometry.

The three sonars differ in where they point and how wide the beam is in elevation, not in the underlying physics. An imaging sonar has a beam wide in elevation: every pixel sums echoes from a tall wedge of water, so the image shows the scene's appearance (highlights, shadows) but loses each return's elevation. A profiling sonar has a beam narrow in elevation, so each beam's strongest return fixes a point in 3D, and the vehicle's motion sweeps the profile into bathymetry. A sidescan is a single fan-shaped beam per side, swept along the track by the vehicle's motion.

### Imaging sonar

Configured as a fan of N beams over the horizontal field of view, wide in elevation, pointing forward with a configurable tilt. The sonar plugin publishes an 8-bit image in a `SonarImage` message, made by applying time-varied gain for spreading and absorption, `tvg_spreading`·log₁₀R + 2αR in dB (30 log R by default), then the gain, which sets full scale (fixed by default), then a fixed mapping of the top `dynamic_range` dB below full scale (60 by default) onto 1 to 255, linear in dB, with 0 for anything weaker, giving the device's 8-bit beam × sample matrix. The gain is fixed by default, so a target's brightness is the same in every frame and from one run to the next, the absolute level that classification needs; `auto` sets it from each frame's own median and peak echo, which is easier to look at but erases the absolute level, as other per-frame normalization does ([Related work](../design/sonar.md#related-work)), and the gain each frame used is in the gz-transport message but not in the ROS one. Thresholding and color maps, which the ECHO's own viewer applies with its dark point, white point and color map settings, are display choices left to the consumer. The configuration covers wide-fan imaging sonars such as the Sonoptix ECHO and the Teledyne BlueView M900-130 Mk2 (900 kHz, 130°, to 100 m); we use the ECHO for defaults: 256 beams over 120° at 700 kHz, 20° vertical, a 10 µs pulse (7.5 mm in range), and 1024 samples over the range window, set with `samples`.

### Profiling sonar

A real profiling sonar works in three stages: it ensonifies a thin fan, forms the echo intensity across the fan in angle and range, then detects the bottom and rejects outliers on the device, delivering soundings. The simulation follows the same stages.

1. The engine runs exactly as for the imaging sonar, configured as a fan that is narrow along track (a few degrees) and wide across track, pointing down. It produces the intensity matrix of the thin slice, beam by range sample.
2. Bottom detection in that matrix gives the soundings the sonar plugin publishes in a `SonarDetections` message, each an angle, a two-way travel time, an intensity (beamformed detection only) and a flag. Beamformed detection takes, per beam, the strongest return above a threshold and flags returns inconsistent with their neighbors; angle-of-arrival detection keeps the strongest echo in each of `max_soundings` sectors of the fan. Both add range noise that grows as the signal-to-noise ratio falls. Where nothing exceeds the threshold, as at grazing angles and over weak surfaces, the beam drops out.
3. The soundings are published, a two-way travel time and an angle per detection. Optionally the intensity matrix from step 1 is published as well, as water-column data, so a team can write its own bottom detection; it is on by default only if the exemplar exposes it.

Devices differ in how they get the angle, and the simulation covers both. A beamformed profiler reports one sounding per beam at fixed beam angles. An angle-of-arrival profiler, such as the Cerulean Surveyor 240-16, transmits one thin fan (4° by 80°), estimates the direction of the strongest echoes from a small receive array (16 elements), and reports a variable number of soundings per ping (10 to 20), each with its own angle; the device reports no intensity, and neither does the simulation: the level of each sounding is NaN. For the second kind, the simulation keeps the strongest detection in each of N sectors across the fan, with angle noise. Neither kind needs phase in the simulation, because only the soundings leave the device.

The bathymetric work that a large-ocean multibeam needs (sound-speed ray tracing, multi-sector timing) is unnecessary at 30 m or less. We use the Surveyor 240-16 for defaults: angle-of-arrival detection, 240 kHz, a 4° by 80° fan, up to 20 soundings per ping, 200 to 800 range steps; the simulation's default window reaches 50 m, the device up to 100 m. The same sensor mounts under the BlueBoat or on the base of the BlueROV2, looking down.

### Sidescan

Configured as one beam per side, narrow along track and wide in elevation, pointing to the side with a depression angle set by the mount; on the BlueBoat each side points 20° down. One ping produces one line; the line-by-line waterfall and any mosaic are built by the consumer from the vehicle's motion, as with the real sensor, so the vessel's roll, pitch and yaw enter the data without special handling. The sonar plugin publishes each side's line in a `SonarImage` message: each sample in dB as float32, with time-varied gain for spreading and absorption applied by default, as sidescan viewers expect. The time-varied gain is an exact term, `tvg_spreading`·log₁₀R + 2αR in dB, and the gz-transport message carries it for every sample along with the gain, so a consumer can take both out; `marine_acoustic_msgs/ProjectedSonarImage` has no field for either, so on the ROS side `tvg` set to `none` and a fixed `gain` publish the received level directly. The gain is fixed by default; set to `auto`, it is smoothed across pings with a time constant of about a second, as real sidescans do: set ping by ping, it darkens every line that holds a bright target and stripes the waterfall. The Omniscan scales its dB values into uint16 for its link, which the simulation has no need to copy. The Omniscan defaults: 450 kHz, 0.5° by 50°, no tilt, 600 samples, far field beyond 9 m. The nadir gap, the first bottom return, and the grazing-angle dependence of the seabed return all follow from the geometry and the backscatter law.

## Known limits

- Waves do not move a sonar's platform in the shipped sonar worlds: they use the flat buoyancy, so a vehicle does not roll or heave with the waves ([Waves and physics today](waves.md#waves-and-physics-today)).
- Several vehicles with sonars in one world work, but their cost has been measured only in the one case under [Sonar performance](#sonar-performance).
- The model has been checked against itself and against POSIM, not yet against recordings from the real devices (see [Testing](../design/sonar.md#testing)).
- The shallow, near-isovelocity water lets the engine ignore refraction and propagation modeling: paths are straight, and sound speed is a single configured value. Multipath, the bounces off the surface and the seabed that matter for a sidescan in shallow water, is not modeled yet; the water surface is hidden from the sonar.

## Where it sits among the alternatives

The table lists the alternatives, from least to most physical, and so from least to most computation. Neither acousticians nor roboticists share one set of names for them, and robotics papers call the second, third and fourth all "physics-based", so we name each by what it computes and list the other names a reader will meet.

| Model | Also called | What it does | Examples | Why not here |
|---|---|---|---|---|
| Image-based conversion | Depth-camera based, image processing | Renders the scene with a camera, as depth or normals, and converts the picture into a sonar fan | The depth-camera sonar of UUV Simulator and DAVE, UWSim, ACOUSIM ([Basha S and Nambiar 2026](https://arxiv.org/abs/2605.19712)) | Intensities are not physical and often normalized away, and the output carries no geometry; classification cues are not trustworthy |
| Geometric model with Lambertian shading | Ray tracing or ray casting, rasterization, octree projection, tube tracing; geometry-driven ([Attia et al. 2026](https://arxiv.org/abs/2606.06130)) | Finds range, bearing and shadows from the geometry, by casting rays or rasterizing, and shades each hit with a cosine law | HoloOcean (octree projection in [Potokar et al. 2022](https://publications.ri.cmu.edu/resolve/2022/10/Potokar22icra.pdf), ray casting in HoloOcean 2.0), OceanSim (GPU ray tracing, [Song et al. 2025](https://arxiv.org/abs/2503.01074)), Stonefish, MARUS | Range, bearing and shadows are right, but brightness does not follow the area seen, absorption or the beam pattern, which is where the harder detection and classification levels live |
| Sonar-equation model | Incoherent intensity model; energy based ([Guériot and Sintes 2011](https://doi.org/10.5772/18029)) | As described above | This design; SideScanSim | |
| Coherent point-scattering model | Point-based scattering model ([Brown et al. 2017](https://doi.org/10.1121/1.4976584)), point scatterer approach, time-series model; for large targets, facets with the Kirchhoff approximation | Gives each scatterer a complex amplitude and sums the waves in each beam, so speckle and sidelobes emerge from interference | DAVE, now POSIM ([Choi et al. 2021](https://doi.org/10.3389/frobt.2021.706646)); Penn State's PoSSM | Heavier, usually needing a GPU toolkit, and the phase it computes is never seen by a team, which receives beamformed intensity |
| Propagation-model driven | Acoustic propagation models (ray tracing such as Bellhop, normal modes, parabolic equation); the nearby established term, sonar performance model, predicts detection rather than images | Adds sound-speed refraction, multipath and reverberation from ocean acoustic propagation models | APL-UW's Sonar Simulation Toolset ([TR 0702](https://www.apl.washington.edu/research/downloads/publications/tr_0702.pdf)) | Built for sonar design, not for real-time robotics, and unnecessary in water no deeper than 30 m |

The backscatter law is a separate choice from the model: Lambert's law, the Kirchhoff approximation, small-roughness perturbation, or the APL-UW models, any of which the second to fourth models can use. Ours, and why we chose it, is under Backscatter in [The model and its components](../design/sonar.md#the-model-and-its-components).

## Why this level suits the use cases

In the [driving use cases](../design/sonar.md#use-cases), perception consumes what a real sonar delivers after beamforming, and mapping consumes soundings. The simulation produces exactly those data artifacts: for the imaging sonar, a matrix of 8-bit intensities with one column per beam and one row per range sample, which a viewer draws as a fan-shaped image; for the sidescan, one line of intensities in dB per ping, which the consumer stacks into a waterfall and georeferences into a mosaic; and for the profiling sonar, soundings, a travel time and an angle per detection, which the consumer turns into a point cloud. This level matches the focus of the challenge, which is classification and shared autonomy, not beamforming and signal processing.

## Sonar performance

This section measures how much each simulated sonar slows a world, and how much a GPU matters, in one representative case: the shipwreck world with a BlueROV2 and a BlueBoat, on one workstation.

A simulated sonar is one of the more expensive sensors in a world. The imaging sonar alone takes this world to 0.78 of real time, all three sonars together to about 0.7, and a GPU makes little difference. The numbers are a rough assessment, each measured once on one machine.

Each ping

1. renders the scene from the sonar,
2. reads the images back from the GPU, and
3. turns tens of thousands of hits into beams and samples on the CPU.

### What was measured

The shipwreck world (`sonar_shipwreck.sdf`), with a BlueROV2 4 m down beside the wreck and a BlueBoat on the surface near it, both in view of the wreck. Six sets of sonars, each sonar at its default 10 Hz and, except in the last, with a subscriber on its topic, since a sonar pings only while something listens:

- none;
- the ROV's imaging sonar (Sonoptix ECHO, 768 samples to 15 m);
- the BlueBoat's sidescan (Omniscan 450 SS, both sides);
- a profiling sonar on the ROV (Surveyor 240-16, looking down);
- all three at once;
- all three at once, with nobody subscribed.

Each ran headless for 30 s, once with the GPU and once with llvmpipe, Mesa's software renderer on the CPU, on a workstation with 12 CPU cores (24 threads) and an NVIDIA RTX 2070 SUPER, inside [drydock](https://github.com/HonuRobotics/drydock)'s `maritime` container.

### Results

```{figure} ../design/images/sonar-rtf.svg
:alt: Horizontal bars of the real time factor for each set of sonars, with a GPU and with llvmpipe (CPU only).

The shipwreck world's real time factor for each set of sonars, with a GPU and with llvmpipe. The world runs no faster than real time, so 1.0 is its ceiling.
```

- The imaging sonar costs the most: it alone takes the world to 0.78 of real time. Its fan is wide and tall, so it draws far more pixels per ping than the sidescan's and profiler's thin fans.
- The BlueBoat's sidescan alone takes the world to 0.89, a profiler to 0.92.
- The costs add up: all three together run at about 0.7 of real time (0.71 with the GPU, 0.64 without).
- A sonar nobody listens to costs almost nothing: with all three fitted and no subscriber, the world runs at 0.99, as it does with no sonar.
- A GPU makes little difference: llvmpipe is within 0.05 of the GPU for each sonar alone and 0.07 behind with all three, and the same within the noise for the sidescan and the profiler.

### Why the GPU matters little

```{figure} ../design/images/sonar-ping-flow.svg
:alt: Swimlane chart of one ping on three threads. Simulation thread: gz-sim steps the world. Rendering thread: the Sensors system updates the scene, the sonar plugin asks for a render, gz-rendering draws depth and segmentation and copies them to the CPU, the only step on the GPU. Sonar worker thread: gz_sonar turns the images into hits on one core, the engine computes beams and samples on up to eight cores, and the levels and message are made on one core

One ping. Only the shaded step uses the GPU; the simulation waits for the rendering thread, and the sonar's worker runs alongside it.
```

A ping has four significant steps, and only the first, drawing the images, uses the GPU. The other three, turning the images into hits, the engine, and making the published message, run on the CPU whatever the hardware, so a GPU speeds up only part of the work. Without one, llvmpipe draws on the CPU instead, at a cost that stays modest in a scene of this size.

The software involved:

- [gz-sim's Sensors system](https://gazebosim.org/api/sim/10/classgz_1_1sim_1_1systems_1_1Sensors.html), which every vehicle world loads, owns the rendering thread; gz-sim waits for it whenever a sensor is due, so its time is what slows the world.
- gz-rendering (Ogre 2) draws the images, on the GPU if there is one.
- `gz-maritime-sonar-system`, the sonar plugin, asks for each ping's render and gives every sonar sensor a worker thread of its own (the sidescan's two sides are two sensors, so two workers). On each ping the worker runs the `gz_sonar` model, and for the engine step it hands the work to one pool of threads shared by every sonar in the process: one per hardware thread, at most eight in all, the worker included. Sonars whose pings coincide take turns at the pool, so a small ping can wait for a large one; `<threads>1</threads>` in a sonar's `<gz:sonar>` keeps its pings on its own worker, with no wait. The worker runs alongside the simulation and slows it only if pings arrive faster than it finishes them.

### Recommendations

- All sonar sims are computationally costly, so activate a sonar only where the scenario uses it. A sonar with no subscriber does not ping, so one that is fitted but not listened to is nearly free.
- Imaging sonar (wide beam) sim is more costly than the profiling and side scan (narrow beam).  A single imaging sonar costs about a fifth of real time, a sidescan about a tenth, a profiler less.
- A GPU is not required for scenes of this size. Without one, expect about the same real time factor.
- More CPU cores help more than a faster GPU: most of each ping's work is on the CPU. The engine step of all the sonars together uses at most eight of them; each sonar's worker and the simulation use the others.
- To make a sonar cheaper, lower its rate, its range window and samples, or `rays_per_beam` (the [advanced parameters](../reference/plugins/sonar.md#advanced-parameters) in the reference), at a cost in fidelity to check on the scene at hand. Truth labels cost little: the segmentation they come from is drawn anyway.

To try llvmpipe in drydock, start `gz sim` with `__GLX_VENDOR_LIBRARY_NAME=mesa LIBGL_ALWAYS_SOFTWARE=1`, and for headless rendering also `__EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/50_mesa.json MESA_LOADER_DRIVER_OVERRIDE=kms_swrast`. Ogre's log, `~/.gz/rendering/ogre2.log`, names the renderer it used.
