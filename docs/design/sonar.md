# Sonar simulation design

Status: implemented, under review, 2026-11-22.

## Use cases

The sonar simulation exists so that a team can develop underwater perception and mapping in simulation and run the same pipeline on the real vehicle. The driving case is the Virtual RobotX 2027 competition, but the needs are generic to small marine robots working in shallow harbor water:

1. Detect and classify objects underwater, from a strong, simple target (a hollow sphere) up to lookalike shapes, low-contrast objects and clutter near structures, including when the camera cannot see.
2. Measure the range and bearing to a nearby object precisely enough to report its position in the world.
3. Decide whether a space (a dock bay, a route) is clear of submerged obstructions.
4. Survey an area and produce a georeferenced map product of the seabed and an object on it, such as a shipwreck, from a surface vehicle, an underwater vehicle, or both. For development, the map product is a georeferenced point cloud that fuses sonar data with the vehicle's positioning, and it is scored by its geometric difference from the simulation's ground truth.

The water is shallow: nominally 3 to 12 m, at most 30 m.

The simulation is used for scored competition runs as well as development, so it must be repeatable from a seed, run on the evaluation hardware alongside several vehicles, and expose difficulty through a small set of documented parameters. The scoring hardware has a GPU, and the sonar must hold its configured rate there; it must also run, more slowly, on any machine that can run Gazebo's cameras, so that no team needs a GPU to develop.

## Sonars in scope

| Sonar | Where | Use cases | Exemplar | Native product of the exemplar |
|---|---|---|---|---|
| Imaging sonar (forward-looking multibeam) | UUV, looking forward | 1, 2, 3 | Sonoptix ECHO (defaults): 400 kHz to 100 m or 700 kHz to 30 m, 256 beams over 90° or 120°, 20° vertical, up to 25 Hz. Also, for example, Teledyne BlueView M900-130 Mk2: 900 kHz, 130°, to 100 m | uint8 matrix, one column per beam and one row per range sample |
| Profiling sonar (downward multibeam) | UUV looking down, or USV | 4 | Cerulean Surveyor 240-16 (defaults): 240 kHz, angle of arrival, 4° along track by 80° across, 10 to 20 soundings per ping, up to 100 m, up to 20 Hz. Also, for example, a beamformed profiler such as the Teledyne Odom MB2: 200 to 460 kHz, 1.8° by 1.8° beams | Soundings: a range and an angle per detection, sometimes with water-column intensity |
| Sidescan | USV, one bar under the hull with a transducer on each side | 4 | Cerulean Omniscan 450 SS: 450 kHz, 0.5° along track by 50° vertical, up to 150 m, up to 20 Hz | One line per ping: 200 to 1200 uint16 samples in dB, with range start, length, gain and sound speed |

A UUV carries a sonar looking forward, one looking down, or both; the BlueROV2's chassis has one sonar slot, for the Ping360, so these sonars go on by free placement. A USV carries the sidescan, the profiling sonar, or both.

Out of scope: single-beam echosounders and altimeters, interferometric sidescan, synthetic aperture sonar, sub-bottom profilers, mechanically scanned sonars (imaging or profiling), 3D sonars with a two-dimensional receive array, acoustic positioning (USBL, LBL) and acoustic communication, which is a separate design.

What each of the three returns, and how they differ, is in [Sonar](../explanation/sonar.md#what-each-sonar-returns).

### Glossary

How this project uses the terms. The field uses several of them loosely, so the synonyms column says what else a reader may meet and what we avoid.

| Term | How we use it | Synonyms and terms we avoid |
|---|---|---|
| Multibeam sonar | A sonar whose array forms many beams at once, side by side across a fan. In this project a multibeam sonar is either an imaging sonar or a profiling sonar. | "Multibeam" alone means a profiling sonar to hydrographers and often an imaging sonar in robotics papers; we always say which. |
| Imaging sonar | A multibeam sonar whose beams are wide in elevation. Its product is an intensity image in range and bearing; the elevation of each return is lost. | Forward-looking sonar (FLS), multibeam imaging sonar, 2D sonar, acoustic camera (usually for the highest-frequency units). We avoid FLS as a type name, because it names the pointing direction: a profiler or a 3D sonar can also look forward. |
| Profiling sonar | A multibeam sonar that ensonifies a thin fan, narrow along track and wide across it. Inside the device it has the echo intensity of the fan in angle and range, a thin-slice image of the scene; it detects the bottom in it, rejects outliers, and delivers soundings: a range and an angle per detection. Motion sweeps the profiles into bathymetry. | Multibeam echosounder (MBES), bathymetric multibeam, swath sonar, multibeam profiler. Water column is the name for the intensity before detection, when a device exposes it. Not a sub-bottom profiler, which images layers beneath the seabed. |
| Sidescan sonar | One beam per side, narrow along track and wide in elevation, pointing sideways. Each ping gives one intensity line per side; motion along the track builds the image. | Side-scan, side scan, SSS. It is not a multibeam sonar in this project. |
| Ping | One transmission and the echoes received from it. | Shot, frame (for an imaging sonar's image). |
| Beam | One direction the sonar resolves within a ping. | Channel (in some vendor formats). |
| Sample | One time step of a beam's received echo, which corresponds to one range, at 2R/c. | Range bin, bin, row (in the ECHO's matrix). |
| Azimuth, elevation | The angles across a fan and out of it: for an imaging sonar, horizontal and vertical; for a sidescan, along track and across the swath. | Horizontal and vertical field of view (FOV), beam width and beam height (Cerulean). |
| Beam width | The angle between the −3 dB points of a beam's two-way response. | Beam angle, opening angle. |
| Incidence angle, grazing angle | The angle between the ray and the surface normal (incidence), or between the ray and the surface itself (grazing). They add to 90°. | Angle of incidence. Seabed backscatter is usually quoted against grazing angle. |
| Waterfall, mosaic | A waterfall stacks sidescan lines in ping order, in the sonar's own frame. A mosaic places them in the world from the vehicle's position and heading. | Sidescan image, georeferenced image. |



## Related work

A survey of the field in November 2026 found the following.

| Simulator | Sonar model | Fidelity | What we take from it |
|---|---|---|---|
| DAVE, now [IOES-Lab/POSIM](https://github.com/IOES-Lab/POSIM) (Gazebo Jetty, ROS 2 Lyrical, Apache-2.0) | Point scattering on depth-camera rays, complex Gaussian amplitudes, beam pattern, per-beam time series; CPU, CUDA and WGPU back ends; publishes `marine_acoustic_msgs/ProjectedSonarImage` | Coherent point scattering on rasterized geometry, the only open model at this level | The output contract, the depth-camera sampling, and the scattering formulation, as ideas and, where useful, adapted code. Its absorption constant suits about 100 kHz rather than the MHz heads it ships, its back ends disagree numerically, and it has not been validated quantitatively against real data |
| HoloOcean (Unreal; papers: [simulator](https://doi.org/10.1109/ICRA46639.2022.9812353), ICRA 2022; [sonar](https://doi.org/10.1109/IROS47612.2022.9981119), IROS 2022) | Octree, ray-cast and GPU back ends; cosine and impedance shading, mean per bin, heuristic noise; imaging, profiling, sidescan, single beam | Geometric (octree projection; ray casting in development for HoloOcean 2.0) with partial intensity physics | That one engine can serve imaging, profiling and sidescan by configuration. Averaging per bin, instead of summing, removes the dependence on ensonified area |
| [Stonefish](https://github.com/patrykcieslak/stonefish) (OpenGL, GPL-3.0) | Rasterize and bin per beam column; correct ping timing from 2R/c | Image-based to geometric | Ping timing; the GPL rules out reusing code |
| [OceanSim](https://github.com/umfieldrobotics/OceanSim) (Isaac Sim) | GPU ray-traced point cloud, cosine and attenuation, normalized by range | Geometric | Normalizing per frame or row erases the absolute intensity that classification needs |
| [MARUS](https://github.com/MARUSimulator) (Unity) | CPU ray casts, cosine-squared shading; labeled dataset export | Geometric | Per-return object labels for training data |
| [SMaRC](https://github.com/smarc-project) (Unity, plus auvlib) | Cheap runtime sidescan with the real vehicle's message; differentiable renderers fitted to real surveys offline | Geometric at run time | A sidescan message modeled on the real sensor's packet, so the same consumer runs on both |

Three findings carry into this design. Of the perception simulators only POSIM puts the geometry (beam angles, range per sample) in its output, as a `ProjectedSonarImage`; from the others a consumer receives a picture without its coordinate system. Where users have measured transfer to real data, geometric tasks transfer (feature matching trained on HoloOcean beat LightGlue on real tank data) and intensity and noise do not (a HoloOcean-trained denoiser failed on real data). And Gazebo itself has no sonar sensor; gz-sensors issue #19 has been open since 2020.

## Theory of operation

This section describes the model component by component, with references for the details. What the model computes, what each sonar returns, the known limits, where it sits among the alternative approaches and why it suits the driving use cases are in [Sonar](../explanation/sonar.md).

### The model and its components

All three sonars use this one engine, also called an incoherent intensity model. It treats every surface the sonar sees as a patch made of many small, independent scatterers, and its result is the echo intensity in every beam and range sample, which is then turned into what the real device delivers: the message the sonar plugin publishes (see Output, below). Coiras and Groen, ["Simulation and 3D reconstruction of side-looking sonar images"](https://doi.org/10.5772/39406) (in *Advances in Sonar Technology*, 2009, open access), derive this model in "Sonar simulation": from the wave equation and point scattering down to the Lambertian, incoherent form used here. Sena and Santos Neto, ["SideScanSim: an open-source side-scan sonar simulator"](https://sol.sbc.org.br/index.php/erbase/article/download/46318/46077/) (2026, with an [open implementation](https://github.com/andreluissena/SideScanSim)), write out the same ingredients in a few lines each: the sonar equation with spreading and Francois–Garrison absorption, Lambert's law for the seabed, time-varied gain, and speckle as an exponentially distributed intensity. Short introduction to the ["SONAR equation"](https://dosits.org/science/advanced-topics/sonar-equation/).

The terms of the sonar equation, and what we model for each, are in the table under [What the model computes](../explanation/sonar.md#what-the-model-computes).

The contribution of a ray hitting a surface at range R and incidence θ is proportional to b²(φ, ψ) · σ(θ) · A / R⁴ · 10^(−2αR/10), where b is the one-way beam pattern at the ray's azimuth φ and elevation ψ, A = R² ΔΩ / cos θ is the area the ray's solid angle ΔΩ covers on the surface, and α is the absorption in dB per meter. The source level is a constant, which the gain applied before the levels are published absorbs.

```mermaid
flowchart LR
  G["Geometry<br/><i>range, incidence, label per ray</i>"] --> E["Transmission loss and backscatter<br/><i>echo level per ray</i>"]
  E --> B["Sonar<br/><i>beam pattern, pulse length, binning</i>"]
  B --> S["Fluctuations<br/><i>speckle and noise, seeded</i>"]
  S --> R["Output<br/><i>TVG, gain, dB, 8-bit; or detect range</i>"]
```

#### Geometry

For each ping, a fan of rays covers the sonar's field of view at finer resolution than the beams, in azimuth and in elevation. In elevation the rays reach past the beam's −3 dB edge, to `elevation_span` half-widths of the vertical beam (three for the imaging sonar, where the pattern is 27 dB down), so the seabed shows faintly before the main beam reaches it, as on a real sonar; the fan then stops, a sampling limit rather than physics. Each ray returns the range to the first surface it hits, the incidence angle there, and the acoustic properties of that surface. Taking only the first hit along each ray produces acoustic shadows without any extra step. In Gazebo the rays come from gz-rendering: a depth camera gives the range, read at each ray's exact direction by interpolating 1/z between pixels, which is exact on a plane, also one seen at a grazing angle, where depth changes fast from pixel to pixel but 1/z stays affine; a seabed that is not quite a plane (a mesh's creases, an undulation) is read the same way, as long as 1/z bends by less than half its change from one pixel to the next; at a step or a silhouette, where it bends by as much as it changes, the nearest pixel is kept instead; a segmentation camera gives the entity hit; and normals come from neighboring hits on the ray grid that are on the same surface: with the same label, and with a jump in range no larger than a surface at 45° incidence would give across the angle between the two rays, or a larger jump that a third ray carries on, 1/range changing by about as much again to the next ray along the grid, as it does on a plane at any grazing angle and does not past the edge of a plate with a wall behind it; a hit whose normal cannot be estimated, on an object one ray wide, is given an incidence of 45°, a plain diffuse return with no glint, rather than the strongest return head on. This was measured at 0.02 mm median range error on a box on a seabed; gz-rendering's ray sensor (GpuRays) was rejected for an error floor of about 8 mm and no normals. Reading between pixels has two limits: detail finer than a pixel, such as ripples shorter than the stretch of seabed one pixel covers, is not in the depth image at all; and steps that repeat about one pixel row apart, such as stairs seen at a grazing angle, read as a ramp, which puts some rays in open water above a tread. Depth cameras report depth along their optical axis, which the sampler converts to range along the ray.

#### Transmission loss

Two-way spherical spreading, 1/R⁴ in intensity (40 log R in dB), and absorption over the two-way path. Absorption comes from the Francois–Garrison equations at the configured frequency, temperature and salinity, at the surface, not from a fixed constant. What this leaves out is under [Known limits](../explanation/sonar.md#known-limits).

#### Backscatter

The backscatter is σ(θ) = μ cos²θ + R²/(8πw²) · exp(−θ²/2w²): Lambert's law for rough, diffuse scattering, per unit area (μ times the square of the sine of the grazing angle), with μ a property of the surface, plus an optional Gaussian specular lobe of angular width w for smooth objects, which return strongly only near normal incidence. The lobe is the Kirchhoff approximation near normal incidence for facet slopes of rms w, so its strength is set by R², the square of the reflection coefficient at normal incidence, and the 1/(8πw²) makes it carry the energy of a mirror: a sphere of radius a returns R² a²/4, the target strength of a rigid sphere when R² = 1, whatever the width. A wider lobe shows the glint over more viewing angles at a lower peak. μ is the backscattering cross section per unit area and per unit solid angle at normal incidence, and 10 log₁₀ μ is the backscattering strength the literature tabulates ([APL-UW TR 9407](https://apps.dtic.mil/sti/pdfs/ADB199453.pdf) (1994; approved for public release in 1997), Section IV.C.2, Eq. 34, p. IV-22). The law is the acoustic form of [Lambertian reflectance](https://en.wikipedia.org/wiki/Lambertian_reflectance), which in optics has a single cosine. The square comes from the two legs of a monostatic sonar: a tilted patch both intercepts less of the beam and scatters less of it back. Because the engine multiplies σ by the area each ray covers, which grows as 1/cosθ, one ray's return falls as cosθ, the same curve as the optical cosine shading many simulators apply per hit. What the sonar equation adds is the scale: μ is a measured backscatter strength, so the seabed values in the literature apply directly, and summing over area makes a return follow the area the beam ensonifies. Lambert's law is the standard first-order law for diffuse seabed backscatter, with one parameter (Mackenzie measured μ ≈ −27 dB), and fits at intermediate grazing angles; near normal incidence the specular lobe takes over, and at very low grazing angles real seabeds depart from it. A richer law, such as the APL-UW models, would drop into the same place. Each surface's values come from SDF, as described in [Acoustic properties of the scene](#acoustic-properties-of-the-scene).

#### Sonar

Each ray's contribution is added (not averaged) into the beams according to the beam pattern, so sidelobes appear around bright targets, and into the range sample at 2R/c, spread uniformly over the wider of the pulse length and the range interval the ray's footprint covers on a slanted surface. The sampler measures that interval from the ranges the ray's neighbors on the grid hit on the same surface, by the same test as for normals: on a plane seen at any grazing angle the footprints meet as far as the ray spacing lets them, and at the edge of a target, where the neighbor misses it or hits something farther back, even another part of the same model, the footprint stays small instead of smearing the target in range. Without neighbors the engine estimates it from the incidence angle, capped at 8 samples. Summing over the elevation of a beam reproduces the imaging sonar's elevation ambiguity; for the narrow beams of the profiler and the narrow along-track width of the sidescan it collapses to almost nothing.

#### Fluctuations

A noise floor is added to each sample's intensity as a received level, the receiver's ambient and electronic noise, and the sum is multiplied by one exponentially distributed random factor, the statistics of fully developed speckle from many unresolved scatterers: echo and noise add as one Gaussian field, so where they are equal the contrast stays at 1, where two independent draws would give 0.71. The noise enters before the time-varied gain and the gain, as in a real receiver, so in the published levels it rises with range as the time-varied gain does, and an echo that spreading and absorption have weakened below it is lost: range, frequency and salinity limit what the sonar sees. Every random draw comes from a generator seeded from the sonar system's `<seed>`, the sensor's name and the ping number, so a run is reproducible.

#### Output

What a real device delivers differs by sonar, so what the sonar plugin publishes does too (in the `SonarImage` and `SonarDetections` messages under [Messages](../reference/plugins/sonar.md#messages)): an 8-bit image for the [imaging sonar](../explanation/sonar.md#imaging-sonar), a line in dB for the [sidescan](../explanation/sonar.md#sidescan), and soundings for the [profiling sonar](../explanation/sonar.md#profiling-sonar).

### Acoustic properties of the scene

Each surface needs the two backscatter terms above: the Lambert strength μ and, for smooth objects, the specular strength R² and width w. Materials of a mesh part live in its `.glb`, and the SDF `<visual>` of a `.glb` must not declare a `<material>`, so acoustic properties cannot come from SDF materials; the simple targets in `gz_sonar`, primitives with no mesh, keep an SDF material for their color. They are set with `gz:` attributes on the `<visual>` or `<model>`, the way the project already marks collisions for buoyancy and wind. Strengths are in dB (10 log₁₀ μ and 10 log₁₀ R²), the form backscatter is quoted in the literature, and the width is in radians, as SDF gives every angle. Ground truth labels come from the same pass: each ray knows which entity it hit. Labels are the segmentation camera's 8 bits, one id per model and property set for the whole world, so a world can tell 254 surfaces apart; past that, the rest share one id with the default properties, and labeling per ping by range is the way beyond it.

The specular term is never on by default, because a glint on every flat face would make everything look smooth.

The seabed is named in the world rather than marked, because site worlds take their terrain from Fuel models that we do not edit: the sonar system's `<seabed>` lists the seabed models and their values.

The attributes and elements, how they take precedence, and a sense of scale for each value are in the [Sonar reference](../reference/plugins/sonar.md#acoustic-properties-of-the-scene).

### Comparison with POSIM

The alternatives, from least to most physical, are in [Sonar](../explanation/sonar.md#where-it-sits-among-the-alternatives).

We use POSIM, the continuation of DAVE's multibeam model ([Choi et al. 2021](https://doi.org/10.3389/frobt.2021.706646)), as the principal constraint and comparison for this design: the reference one level up. It samples the scene the same way, with a depth camera, and adds what our model approximates: the phase of each echo, so speckle and sidelobes come out of interference instead of being applied statistically. Our images were compared with POSIM's on the same scenes. That is one simulation against another, both approximations, so POSIM is not taken as truth and does not over-constrain the design. Agreement, as on target ranges, bearings and shadows, says the incoherent approximation is enough for the driving use cases. A difference should trace to a known difference between the models, such as our tapered vertical beam against its hard ±10° edge, our per-surface backscatter against its single reflectivity, or our shaded sidelobes against its beam pattern; where it traces to a deliberate choice of ours, we keep the choice rather than match POSIM. Its backscatter is simpler than ours, the same Lambert form with one reflectivity for every surface and no specular term, so the comparison checks how the image is formed, not the backscatter.

## Interface

### SDF

The sensor's elements, the world system's and their limits are in the [Sonar reference](../reference/plugins/sonar.md). The world system, `gz::sim::maritime::Sonar`, draws each sonar's cameras on the rendering thread of gz-sim's Sensors system, which the world must load, and joins that thread's render events only while the world has a sonar, so a world without a sonar pays nothing. Where gz-sim has the on-demand render events (gz-sim 10 and 8 since late 2026), it joins those and asks for the frames its sonars need: one per ping of a sonar that is pinging, one when a sonar starts or stops pinging or changes its rate (so its first ping at the new rate is not lost), and one when a sonar or target comes or goes, again at the next step while such a change waits for a later frame; the Sensors system renders no other frame for it. With an older gz-sim it joins PreRender and Render, which make the rendering thread run every physics step. Pings are scheduled in nanoseconds of sim time on each sonar's rate grid, ping k at k divided by the rate, and stamped with the time of the scene they saw; a slow ping holds the simulation back rather than being dropped. A sonar or target spawned or removed at run time takes effect at the first frame after the update that made the change, so it reaches the same ping in every run, and a world reset starts every sonar over on its grid. The output stays a function of the seed, the scene and its changes.

### Messages

The messages, topics and frames are in the [Sonar reference](../reference/plugins/sonar.md#messages).

Gazebo's side publishes gz-transport messages of its own, and `kai_sonar_bridge` converts them for ROS 2. That keeps ROS out of the Gazebo plugins, unlike POSIM, which publishes ROS 2 from inside the sensor; contributing the conversions to `ros_gz_bridge` later would let the bridge node go.

## Implementation

Everything is built in gz-maritime from components it already uses: gz-sim, gz-sensors, gz-rendering, gz-transport, gz-msgs, gz-math, and on the ROS side `marine_acoustic_msgs`, already installed because `ros_gz_bridge` depends on it. There is no new external dependency, and no CUDA or other GPU toolkit: the GPU is reached only through gz-rendering, which also runs on a CPU-only renderer (Mesa llvmpipe), so one code path serves both.

### Packages

```{mermaid}
flowchart LR
  E["gz_sonar engine<br/>(library, no Gazebo)"] --> S["gz-maritime-sonar-system<br/>(gz-sim world system)"]
  S -- "gz-transport" --> B["kai_sonar_bridge<br/>(ROS 2 node)"]
  P["bluerobotics_models<br/>sonar parts"] -. "fit sensors,<br/>start the bridge" .-> S
  P -.-> B
```

- `gz_sonar`, in two parts.
  - The library: the sonar model, with no Gazebo dependency. `Config` holds the parameters and the three device presets, `Rays` the fan of rays, `Water` the absorption, `Engine` the sonar equation (hits to intensity per beam and sample), `Readout` the published content (gain and levels, the imaging sonar's 8-bit image, the sidescan's dB line, the profiler's soundings), `Random` the seeded draws, `CameraSampler` the step from depth and label images to hits, and `SyntheticScene` analytic shapes for tests.
  - The system plugin, `gz-maritime-sonar-system`: `Sonar` is the world system, `SonarSensor` one sonar with its worker and publishers, `SonarSdf` the reader of `<gz:sonar>` and the acoustic marks. Beside it, the gz-transport messages (`SonarImage`, `SonarDetections`, `SonarLabels`), the walkthrough worlds, target models and example scripts.
- `kai_sonar_bridge`: a ROS 2 node converting the messages to `marine_acoustic_msgs` and drawing the viewing aids.
- In `bluerobotics_models`: the three sonar parts with their frames, one shared xacro for their sensors and one table for the bridge's parameters, so either vehicle carries any sonar from its config, and its launch starts the bridge.

The model is a library so it can be built, tested and run without a simulator: [Render a ping without Gazebo](../how-to/sensors/render-a-ping.md) draws pings from analytic scenes, and the engine tests check them against known answers. Everything Gazebo-specific is in the plugin and everything ROS-specific in the bridge, so the plugin never links ROS and a user without ROS still gets the sonar on gz-transport. The bridge exists because `ros_gz_bridge` does not convert these messages; contributing the conversions there would retire it. The names follow the repo's split between `gz_*` (Gazebo) and `kai_*` (ROS) packages.

### One ping

```{figure} images/sonar-ping-flow.svg
:alt: Swimlane chart of one ping on three threads: gz-sim steps the world; on the rendering thread the Sensors system updates the scene, the sonar plugin asks for a render and gz-rendering draws depth and segmentation on the GPU; on the sonar's worker thread gz_sonar turns the images into hits, computes beams and samples, and publishes

One ping, on three threads. Only the shaded step uses the GPU.
```

1. Each sonar pings on a fixed grid of simulated time, ping k at k divided by its rate.
2. On gz-sim's rendering thread, owned by the Sensors system, the plugin has gz-rendering draw the sonar's cameras: a depth image and a segmentation image. The imaging sonar's 120° fan takes two cameras side by side; a sidescan or profiler's thin fan one or two narrow ones. The water surface, acoustically transparent surfaces and the sonar's own vehicle are hidden while they draw.
3. The images go into a queue, at most two deep, to the sonar's own worker thread.
4. On the worker, `CameraSampler` turns the images into hits (a range, an incidence angle from the neighboring pixels, and the surface's acoustic properties from its label), `Engine` sums their echoes into beams and range samples, and `Readout` makes the published content: the 8-bit image or dB line of a `SonarImage`, or the soundings of a `SonarDetections`.
5. The result is published on gz-transport, stamped with the simulated time of the scene that was drawn, and the bridge republishes it on ROS 2 in the part's frame.

Geometry comes from rendering because a sonar needs a range and a surface for tens of thousands of rays per ping: rendering gives them in one pass, on the same meshes the cameras see. Ray casting against the physics geometry would see collision shapes rather than visuals, and is far slower on detailed meshes. The segmentation image carries the acoustics: each distinct set of acoustic properties gets a label id, so the label image both tells the engine how each hit echoes and is the ground truth the `labels` option publishes.

### Design choices

- One world system for every sonar. Sonars are gz-sim custom sensors, and one system finds and drives all of them, including on vehicles spawned while the world runs. It owns the water and the scene's acoustic defaults, which belong to the world rather than to each sensor, and joins the rendering thread only while a sonar exists, so a world without one pays nothing.
- Determinism over speed. Every random draw is seeded from the world's `<seed>`, the sensor's name and the ping number; a ping is never dropped, the simulation waits instead; and changes at run time (a spawn, a removal, a reset) take effect at the first frame reaching the simulated time they were made. A run therefore repeats exactly, for training data, scoring and debugging.
- Two threads. Only drawing is on the rendering thread, which the simulation waits for; the model, most of a ping's work, runs on the worker alongside the simulation, its engine step spread over one pool of threads that all the sonars of the process share: one per hardware thread, at most eight counting the worker, since a ping gets little faster beyond that and the other cores are left to the simulation. The pool starts with the first sonar and is joined when the last one goes. Sonars whose pings coincide take turns at it, each ping on all the threads, so eight sonars run no more threads than one; taking turns is also faster than running side by side, because a ping works through tens of megabytes and each then has the processor's cache to itself. The cap is fixed (`SonarConfig::threads` in the library lowers one sonar's share; SDF does not expose it), and the output is the same bits for any number of threads. This is why a GPU matters little.
- Presets with open parameters. An empty `<gz:sonar/>` gives the exemplar device for its type, any parameter can be overridden, and values are validated when the sensor loads.
- Messages of our own on gz-transport, standard ones on ROS. The gz-transport messages carry everything the model knows, including each sidescan line's gain and the labels; the ROS side uses `marine_acoustic_msgs`, as real sonar drivers do, so code written for the real device runs unchanged.

The code is our own. Ideas, structure and test cases came from the open implementations: POSIM (sampling the fan with a depth camera, the point-scattering formulation, `ProjectedSonarImage`, and its known issues as a checklist), HoloOcean (one engine for all three sonar types, per-return labels), Stonefish (capping the ping rate at c/2R), MARUS (labeled datasets) and SMaRC (a sidescan output shaped like the real vehicle's).

### Performance

The assessment, and what to expect, are in [Sonar performance](../explanation/sonar-performance.md).

## Testing

The engine's physics is checked by gtests on analytic scenes (`engine_test`, `sampler_test`) and the SDF interface by `sdf_test`, headless, in drydock; the vehicles' sonar parts by bluerobotics_models' tests. The whole-world checks were run on the walkthrough worlds. Whether images look right is left to a person.

| What | How it is checked | Result |
|---|---|---|
| Geometry | A sphere at known range and bearing; a flat seabed (`engine_test`) | Return at 2R/c within one sample, in the right beam |
| Spreading and absorption | The sphere at several ranges, against Francois–Garrison (`engine_test`) | Level falls as 40 log R + 2αR |
| Backscatter and area | A seabed at several grazing angles, patches of different size (`engine_test`) | Lambert's cos²θ; level grows with ensonified area |
| Shadows | A box on the seabed (`engine_test`) | A shadow of the predicted length |
| Beam pattern | A point target across the fan (`engine_test`) | −3 dB width and sidelobe level as configured |
| Elevation ambiguity | Two targets at one range, different elevations (`engine_test`) | Both in the same sample of the same beam |
| Speckle | A uniform seabed (`engine_test`) | Exponentially distributed intensity |
| Published levels | The imaging mapping, the sidescan's time-varied gain, soundings on a flat seabed (`engine_test`) | The documented laws hold; removing the gain recovers the received level |
| Interface | `sdf_test`, `layout_test`; bluerobotics_models' frame and bridge tests | Defaults per device, bad values refused, every parameter swept from tiny to huge and refused or built, camera layouts inside their limits, frames and topics consistent |
| Determinism | The same seed on any thread count, alone and with eight sonars pinging at once (`engine_test`); two runs of a world with a target spawned mid-run | Identical pings; byte-identical messages |
| GPU and CPU-only | The same ping on a GPU and on llvmpipe | The same surfaces, ranges within 4 mm |
| Map product | The shipwreck survey with true and noisy poses | With true poses 95 % of soundings over the wreck within 0.095 m of the true surface; the error grows with the positioning noise |
| Real data (future work) | Recordings of known targets with a real ECHO, Omniscan and Surveyor, not yet available | |

The last row is the only one that would check the model against the world rather than against itself; it waits for recordings.

## Walkthroughs

Each runs from a world, launch files and the example scripts in the repo.

| Walkthrough | Use cases |
|---|---|
| [Render a ping without Gazebo](../how-to/sensors/render-a-ping.md) (contributors) | all |
| [Imaging (forward-looking) sonar from the ROV](../tutorials/sensors/sonar-imaging.md) | 1, 2, 3 |
| [Add a sonar to your vehicle](../how-to/sensors/sonar-add.md) | all |
| [Sonar features: acoustic properties and truth labels](../how-to/sensors/sonar-features.md) | 1, 3 |
| [USV survey examples: profiling and sidescan sonar](../tutorials/sensors/sonar-survey.md), part 1: a pass over the seabed | 4 |
| [USV survey examples: profiling and sidescan sonar](../tutorials/sensors/sonar-survey.md#part-2-map-a-shipwreck), part 2: map a shipwreck | 4 |
