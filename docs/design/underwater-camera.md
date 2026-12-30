# Underwater camera design

Status: implemented. It has not been compared with real footage yet.

This is the design of the packages that make a camera see through water: `gz_water_optics`, `gz_underwater_camera` and `gz_underwater_rendering`. It records the decisions, what else was considered, how the result is checked and what is left. [Underwater optics and cameras](../explanation/optics.md) has the model and its equation, and the settings are in the Reference under [Underwater optics](../reference/plugins/water-optics.md), [Underwater camera](../reference/plugins/underwater-camera.md) and [Underwater rendering](../reference/plugins/underwater-rendering.md).

## Scope

Water dims the light of an object with range, red first; it adds a veil of its own color; and the sunlight has already faded on its way down. Gazebo renders none of this: an ogre2 camera under water sees as if in air.

- A world names its water, for example Jerlov type 3C, and every camera in it sees that water.
- A vehicle's own lamps light the scene, which at depth, at night or in murky water is the only light.
- Forward scatter, marine snow, caustics, the surface seen from below, and the port in front of the lens are included.

```{mermaid}
flowchart LR
  W["World: &lt;plugin WaterOptics&gt;<br/>Jerlov type or coefficients"] --> R["WaterOptics recipe<br/>(world component)"]
  T["water_optics/set topic<br/>(bridged to ROS)"] --> R
  V["Wave field<br/>(water level)"] --> S
  R --> S["WaterOpticsSampler<br/>(any system)"]
  S --> C["Reference camera<br/>CPU, per sensor"]
  S --> G["GPU path<br/>every camera and the GUI"]
```

## Decisions

- **The water's optics belong to the world**, as the waves, the wind and the current do: a recipe any system can read, changed while running. A lidar or a sonar can read the same water later.
- **The model runs in two places.** A camera on the CPU is the measurable reference, and a GPU path serves every camera and the GUI, and must match it. The reference came first, since the quality of perception data cannot be added later.
- **No changes to gz-rendering.** Two changes proposed upstream would simplify the GPU path to one pass per camera, with no patched shader pieces, once a release has both: a depth input for render passes, merged in December 2026 ([gz-rendering #1463](https://github.com/gazebosim/gz-rendering/pull/1463)), and a public hook to customize the Hlms shaders, still open ([gz-rendering #1464](https://github.com/gazebosim/gz-rendering/pull/1464)).
- **Techniques from POSIM, no code.** We learned from it and wrote our own implementation: shading in the material pass, sunlight that fades with depth where a surface is lit rather than on the finished image, the water seen from below as a far veil, marine snow on a grid fixed in the world, and the test that a depth image stays the same byte for byte.
- **No GPL code.** Stonefish is a source of ideas only. The Jerlov table comes from the published optical properties.

## What other projects do

| Project | How | What it models | Notes |
|---|---|---|---|
| POSIM (gz-sim 10, ogre2) | A piece in Ogre's PBS material shader: every surface is shaded under water as it is drawn | Attenuation and veil with one coefficient, sunlight fading with depth, caustics, marine snow | Coefficients fixed in the code, a flat surface, one setting for all, PBS materials only; no lights, blur, noise or port; not validated |
| DAVE, uuv_simulator | CPU, on an RGBD camera's image and depth | The fog model | On 8-bit sRGB; color and depth can be a frame apart; slow |
| OceanSim (Isaac Sim) | GPU kernel on color and depth | The revised model | Checked on a real color chart: 8 to 14° RGB angular error |
| Stonefish (own OpenGL, GPL-3) | In-scene shaders | A Jerlov table, sun scattering, ray-marched light beams, depth-aware blur, marine snow | The most complete real-time model of these |
| HoloOcean, MARUS | Engine fog | Fog | Not physical |
| Gazebo (gz-sim 10) | Nothing | | Its render passes see only the color image, not depth |

That last row decides where a model can run in gz-sim 10.

| | Where | For | Against |
|---|---|---|---|
| A | In the material shading, on every fragment as drawn | Costs little; every camera and the GUI; the true range of each pixel; sees the lights | Global to the scene; each kind of material needs its own piece; one Hlms listener per process |
| B | A compositor pass with depth, per camera | Per sensor; the whole image | A render pass got no depth, so it needed a change in gz-rendering |
| C | Color and depth, then the CPU, per sensor | Works today; exact tests | Slower at high resolution; cannot see the lights |

The reference camera is C, and the GPU path is A. A prototype settled the second choice. In the gz-rendering used here, a pass cannot reach the camera's depth: it chains passes between two color textures, and the depth buffer is Ogre's own. The PBS pixel shader is where lights are evaluated, so A sees them.

## The water

- **From a type to coefficients.** The Jerlov table holds absorption a and scattering b for all ten types at red 625, green 525 and blue 450 nm, from Solonenko and Mobley (2015). From them, β^D = β^B = c = a + b, B∞ = b / c, and K_d is as published. The revised model's β^D ≠ β^B is reached with explicit values.
- **Visibility.** Scenario authors describe water as "5 m visibility", not as attenuation per meter. `<visibility>` sets how far a black target can be seen, 4.8 / c in the green (Zaneveld and Pegau 2003). It scales what the type has above pure water, every channel by the same factor, so clearer water turns bluer and none is clearer than pure water.
- **The water level** follows the wave over each camera, not a fixed z = 0.

## The reference camera

It is a plugin inside an `rgbd_camera`, which already renders color and depth in one pass with one stamp, so the two never come from different frames. The model runs on linear color: sRGB is decoded first and encoded after. Noise follows, then exposure and white balance.

Forward scatter and the port are only here, since both need the whole image. Forward scatter spreads each pixel's light by its own path through the water, so a near object does not bleed into the open water beside it.

## The GPU path

The model is a piece in Ogre's PBS shaders, chained with gz-rendering's own pieces and its Hlms listener. What follows cost the most to find out.

- **Lamps are lit in the shader**, by Ogre's own default model, and hidden from Ogre's lighting so that they count once. Switching Forward+ off by property instead does not work: Ogre still writes its data into the pass buffer, and every field after it moves.
- **Beams** are single scatter along the view ray, marched over the part of the ray inside each lamp's cone, in steps that are denser at the near end. Uniform steps over the whole ray were 57 % off in coastal water, and equi-angular and exponential spacings were worse than the one used.
- **"Brighter near the lens the murkier the water" is not true** with a lamp 35 cm from the lens: in the murkiest water the lamp's light fades before it reaches the view. Clear water carries the beam farther, and murky water keeps it nearer the lamp.
- **The water surface casts no shadow.** It is an opaque mesh to the renderer, and with a sun that casts shadows it left the seabed a quarter as bright.
- **Open water needs something to shade.** Past the last thing in view a camera saw the sky, so a black box around the world, drawn behind everything, carries the veil.
- **Above or below the surface** is decided from the drawn triangle's own normal. The interpolated one is wrong at grazing angles and left a speckled band at the horizon.
- **Beams and snow at half resolution are not possible from a plugin** until a release has that depth input, since they need the depth in an added pass.
- **Caustics** are procedural, scaled by the height of the wave field, not traced from the surface. **Marine snow** is fixed in the world and does not drift.

Speed, quality settings and limits are in the [package README](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_underwater_rendering/README.md).

## How it is checked

Tests compare rendered images with what the model predicts. The figures of the expected results come from the same equations, and `python3 docs/_tools/underwater_camera_figures.py` draws them again.

```{figure} images/uw-test-scenes.svg
The test scenes: colored plates at a range of distances, the same view lowered in depth, the CPU and the GPU on one scene, and a lamp at night.
```

```{figure} images/uw-expected-chart.png
A color chart by range and water, as the model predicts it.
```

```{figure} images/uw-expected-beam.png
A lamp's beam, as the single-scatter model predicts it.
```

| Check | Result |
|---|---|
| The reference camera against the model computed in the test | No difference |
| The GPU path against the reference camera | 0.01 of an 8-bit step on average, 1 at the 99th percentile |
| A lamp-lit plate, faded both ways | Within 1 step |
| A beam against a fine integration, in three waters | Within 2 % |
| A flat port against Snell's law | Within 0.1 pixel |
| Snell's window from below | 48.5°, against 48.6° |
| Depth images, and a camera above the water | Unchanged, byte for byte |

These check the simulation against its own model. The tools to compare it with real footage are ready, following OceanSim's color chart test, and [Check an underwater camera against real footage](../how-to/sensors/underwater-camera-validation.md) explains them.

## Open questions

1. Is there real footage with a color chart to validate against? The target is a mean RGB angular error under 10°.
2. Which camera settings (resolution, field of view, port) match the real BlueROV2?
3. Should the water also degrade the depth camera and the lidar, and when?
4. Why did Snell's window, the view up through the surface, once draw black in a run with a Gerstner sea? Fourteen runs since, with both wave models, all drew the sky.
