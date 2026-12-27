# Underwater optics and cameras

## Seeing through the water

A camera under water sees the water as much as what is in it. The plan is in
[UNDERWATER_CAMERA_PLAN.md](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/UNDERWATER_CAMERA_PLAN.md);
this section grows as it lands.

```{figure} ../design/images/uw-image-formation.svg
What reaches the camera: the object's light, faded with range; the veil the
water adds; and the daylight, faded with depth before it lit anything.
```

**The model.** Per colour channel, a camera at depth z sees an object of
colour J (as lit) at range r as

```
I = J · exp(−β^D r) + B∞(z) · (1 − exp(−β^B r)),    B∞(z) = B∞ · exp(−K_d z)
```

the revised underwater image formation model (Akkaynak and Treibitz, CVPR
2018). The older "fog" model uses one coefficient for both terms; keeping
β^D and β^B apart is what the revised model adds, and what lets a camera
match real images (OceanSim's colour-chart test).

**The water belongs to the world.** Like the waves, the wind and the
current, the water's optics are one recipe on the world entity
(`gz_water_optics`), so every camera sees the same water, a change on the
`water_optics/set` topic reaches all of them at once, and other sensors can
read it later. Depth is measured below the wave field's local surface, not a
flat level.

**Water types, not coefficients.** A world names a Jerlov type, the
oceanographers' classification, and optionally a visibility in metres; the
system derives the coefficients from published optical properties
(Solonenko and Mobley 2015): β^D = β^B = c = a + b, B∞ = b / c, K_d as
measured. Explicit coefficients are there for a matched data set.

```{figure} ../design/images/uw-jerlov-presets.svg
The presets.
```

**The reference camera.** `gz_underwater_camera` applies the model on the
CPU to an `rgbd_camera`'s colour and depth, which one render produces
together, so they never come from different frames. It is slower than a GPU
path would be (640×480 in about 22 ms) but exactly testable: its rendered
test checks the published image against the model computed in the test from
the in-air frame, pixel by pixel, and finds no difference. A GPU path, for
every camera and the GUI, must match it.

**The GPU path.** A render pass in gz-rendering sees only the colour
image, never depth: passes are chained between two colour textures, and the
camera's depth buffer is Ogre's own. So the GPU path does not post-process:
it adds the model to Ogre's PBS pixel shader, where every fragment knows its
view-space position and so its range (the technique POSIM uses; no code
taken from it). gz-rendering's own shader pieces and Hlms listener are
chained, not replaced. It matches the reference camera to 0.01 of a step on
average. What PBS does not shade (the sky, the water surface, markers) is
drawn as in air.

**The surface from below** shows Snell's window: the sky through a
48.6 degree cone overhead, a mirror of the water outside it. The surface
casts no shadow: the sun, and the caustics, reach the seabed under it
whether or not the sun casts shadows.

**Checked against itself first.** Every step is tested against what the
model predicts, generated from the same equations by
`docs/_tools/underwater_camera_figures.py`: a grey target against range,
the scene against depth, a colour chart by range.

```{figure} ../design/images/uw-expected-range.svg
What a camera must show: a 50 % grey target at each range, in three waters.
```

## Water on the lens

The `gz_lens_drops` package puts drops of water
on a camera sensor's images
([Put rain on a camera's lens](../how-to/sensors/lens-drops.md)). Each drop is a small lens: it shows a wide,
upside-down view of the scene, darkens at its rim and blurs, as a real drop
does.

The drops also behave like water on glass:

- They land where the rain moves into the lens, so a forward camera
  catches more at speed or into the wind.
- They stay put until they are big enough to slide, then slide down the
  world, following the boat's roll and pitch.
- They merge, and leave beads and wet trails behind them.
- They dry from the top, keeping their outline, as water on glass does.

### How much rain lands

Rain falls at about 6.5 m/s. What reaches the lens is the part of that
motion, with the wind's drift and the boat's own motion, that goes into
the lens:

- **A camera facing up** gets all of it.
- **A level camera on a still boat in calm air** gets almost none; a
  little comes from splashes off its housing.
- **The same camera on a boat at 5 m/s** gets about three quarters as
  much as one facing up, and more into a headwind.

So the same `<rain_rate>` gives a dry lens in the harbour and a wet one at
speed. The [state topic](../reference/plugins/lens-drops.md#state) reports this as `flux`.

### Limits

- **Image edges.** A drop near the edge would show parts of the scene
  outside the image, which the camera never rendered; they come out a
  little dark.
- **The behaviour is an estimate.** How many drops land per mm/h, their
  sizes, how fast they slide and how blurred they look are not measured on
  a real camera. The
  [package README](https://github.com/HonuRobotics/gz-maritime/tree/lyrical/gz_lens_drops)
  lists every number.
