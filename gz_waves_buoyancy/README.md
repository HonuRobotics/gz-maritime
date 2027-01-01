# gz_waves_buoyancy

Vehicles that float on the waves, not on flat water.

Every world here floats vehicles with `gz-maritime-buoyancy-system` on the
flat plane z = 0, and draws the waves on top: a crest passes through a hull
and moves nothing. This package is the wave field's physics consumer
([Waves design](../docs/design/waves.md)). A world that runs it instead of the flat buoyancy
floats every vehicle on the surface the renderer draws.

## Buoyancy on the waves

`gz-maritime-wave-buoyancy-system` (`gz::sim::maritime::WaveBuoyancy`) is a
world system that reads the same marks as the flat buoyancy: every collision
marked `gz:buoyancy="true"` (a box, a cylinder, a sphere, a capsule, an
ellipsoid or a cone) on any model, spawned later included, found by
`gz_marked_shapes` as the wind and the current find theirs. No vehicle
changes.

Every step, for each marked shape, it:

1. fits a plane through the height of the drawn surface at the shape's
   centre and at the ends of its footprint, along its heading and across it
   (`waves::SurfaceHeight`, which follows the sideways displacement of a
   choppy sea, so the height is that of the surface as drawn);
2. takes the volume of the shape under that plane (gz-math's shapes, as
   `gz_buoyancy` does with its flat plane);
3. pushes the link up with the weight of the water displaced, at the centre
   of that volume, and with the weight of the air displaced by the rest, at
   its centre.

A crest lifts a shape, a trough drops it, and the slope tilts it. Without a
wave field the water is flat at `<water_level>`, and a floating body rests
at the same draft as with the flat buoyancy.

It reads the wave field as the wave system last advanced it, at that
system's `<update_rate>`, and never advances it itself. The analytic
Gerstner engine answers at the step's time whatever the rate; the FFT
engine's surface moves in steps of its update. For smoother forces on the
FFT sea, set `<update_rate>0</update_rate>` on the wave system, which then
advances every step, at a cost in speed.

```xml
<plugin filename="gz-maritime-wave-buoyancy-system"
        name="gz::sim::maritime::WaveBuoyancy">
  <water_density>1025</water_density>   <!-- kg/m^3 -->
  <air_density>1</air_density>          <!-- kg/m^3, above the water -->
  <water_level>0</water_level>          <!-- world z of the still water -->
</plugin>
```

The parameters and their defaults are documented in the source, in [`WaveBuoyancy.hh`](src/systems/WaveBuoyancy.hh).

Run it **instead of** `gz-maritime-buoyancy-system`, never beside it. If
both run, the wave buoyancy leaves every link the flat buoyancy floats (it
gives each one a `Volume` component), with an error, so nothing floats
twice.

## CPU lidars that see the water

A CPU lidar (`type="lidar"`, with `gz-sim-cpu-lidar-system`) has the physics
engine cast its rays against collision shapes, with no rendering. The sea
has no collision, so on its own the lidar sees through it, to the seabed or
to nothing. (A `gpu_lidar` sees the water, but flat at its still level: its
render does not draw the waves.)

`gz-maritime-wave-raycast-system` (`gz::sim::maritime::WaveRaycast`) is a
world system that runs after the physics and takes every ray the physics
has just cast. Where the ray meets the drawn surface (`<water_level>` plus
`waves::SurfaceHeight`, the surface the wave buoyancy floats on) before the
collision it hit, or when it hit nothing, the surface's hit, with its
normal, takes the place of the physics'. The lidars are unchanged: same
topic, same message, same noise. Without a wave field the water is flat at
`<water_level>`.

Only the band of each ray between `<max_wave_height>` below and above the
still water is searched, in 5 cm steps, then narrowed to under a
millimetre; a ray that starts under the water sees no surface.

```xml
<plugin filename="gz-maritime-wave-raycast-system"
        name="gz::sim::maritime::WaveRaycast">
  <water_level>0</water_level>         <!-- world z of the still water -->
  <max_wave_height>5</max_wave_height> <!-- m, highest crest and lowest trough -->
</plugin>
```

It runs at priority 1, after the systems that ask for rays in their
PreUpdate (the CPU lidar's, at the default 0) and after the physics, so
its place among the world's plugins does not matter.

## The model, and its limits

The force is **hydrostatic only**: the weight of the water under the fitted
plane, straight up. Not modelled:

- the wave's pressure changing with depth (Froude-Krylov): a body wholly
  under the water feels still water, where a neutral body 3 m under the
  test wave would orbit about 0.14 m;
- any horizontal wave force: the waves lift and tilt a hull but do not push
  it along;
- the pressure field tilting with the wave: the water pushes straight up,
  not along the surface normal, so a hull heels more than the slope, by
  BM / GM (the test box, 1.3 times);
- water moving with the waves, for a vehicle without `gz_hydrodynamics`:
  only one with Fossen coefficients is damped against it (below). A hull
  with ocean current marks (`gz:ocean_current="true"`) is lifted by the
  waves but not pushed: `gz_ocean_current`'s drag is against the current
  alone.

One plane per shape is right while the shape is short against the
wavelength; the plane averages a chop shorter than the shape. A long hull is
better split into several marked shapes, as the BlueBoat's pontoons already
are. A marked mesh does not float here (it warns once), as the flat
buoyancy floats none.

## Water that moves with the waves

The system also tags the world with `gz_waves`' `WaveCoupling` component
(`gz_waves/include/gz/sim/components/WaveCoupling.hh`, a tag and nothing
else). `gz_hydrodynamics` sees it and damps a vehicle against the current **plus**
the waves' water velocity at its centre of pressure: the surface particle
velocity, faded with depth as e^(-k d), with k the deep-water wavenumber of
the sea's peak period (`waves::WaterVelocity`). The depth is measured from
the drawn surface over that point (`waves::SurfaceHeight`, the one the
buoyancy floats on), above the still water the world's ocean current recipe
gives (`<water_level>`, 0 without a recipe). A vehicle near the surface is
carried back and forth by the waves; one deep down hardly feels them. In a
world without the wave buoyancy, where the waves are only drawn, nothing
changes.

It has a cost: with the FFT engine the water velocity is a second
propagation of the field at each update, on the physics thread. One damped
box on the FFT sea takes about 17 % more wall time and 75 % more CPU than
without it (25 000 steps, 4.1 s against 3.5 s).

## Tests

```bash
colcon test --packages-select gz_waves_buoyancy
```

- `displacement_test`: the volume and centre under, and over, flat, raised,
  lowered and sloping water for every shape that floats, the air's centre of
  a cone, and the fitted plane on still water, on a slope at any heading and
  on a ripple as long as the hull, under a shape standing on end and under a
  plate of no thickness; a mesh displaces nothing.
- `wave_buoyancy_test`:
  - on still water: a box rests level at the flat buoyancy's draft; a box
    heavy forward trims by the angle its metacentric height gives; a box
    whose shape and centre of mass are both off its link origin floats
    level; a body as heavy as the air it displaces hangs in the air;
  - with the flat buoyancy also running, the box floats once, at the flat
    draft;
  - on one long Gerstner wave, the box follows the surface (correlation
    over 0.9, about as far) and pitches with its slope, by the gain the
    hydrostatic model predicts; a neutral sphere 3 m down stays put (the
    limit above);
  - on the FFT engine's slight sea, the box follows the drawn surface;
  - without a wave system, the box rests at its draft under `<water_level>`;
  - densities it cannot use are reported and the defaults float the box; a
    marked mesh falls, with one warning;
  - nothing is pushed while the world is paused; after a reset the box
    floats as before and the world keeps its tag;
  - a reset floats again a box that had been removed, and puts the tag back
    on a world the system was added to after it started.
- `hydrodynamics_waves_test`: two neutral spheres damped by
  `gz_hydrodynamics` under the same wave. The one 0.6 m down swings 0.37 m,
  the one 5 m down 0.12 m, as e^(-k d) predicts. With the still water of
  the ocean current recipe 4.4 m down and both spheres as much lower, the
  same swings: the depth is counted from that level. With the waves only
  drawn, neither moves.

## Not yet

- Wave-coupled physics is opt-in per world: no world in `kai_gazebo` runs
  it yet.
- The wind's and the current's marks still cut a shape at the flat
  `<water_level>`, not at the waves.
- The water's motion fades with depth at one rate, the sea's peak wave's.
  A real sea fades its short waves faster, so deep down the motion is
  overstated: at 30 m, 40 to 80 % more than linear theory at sea states 5
  to 9.
- The waves' velocity is added to the current, so a vehicle is carried
  through its damping alone. The Froude–Krylov force, the undisturbed wave's
  pressure on the displaced volume, is not there, though for a body small
  against the wavelength it is usually the larger one. The added mass's
  share of the water's acceleration is: the plugin differentiates the
  velocity relative to the water, so with the FFT engine, whose velocity
  changes only at the source's `<update_rate>`, a vehicle with plugin added
  mass gets it as spikes. The vehicles here carry none.
- The velocity is sampled at one point, the centre of pressure. A hull
  longer than the chop gets the full velocity of the short waves, where the
  buoyancy averages them over its fitted plane.
- The velocity is the one of the particle at rest at that point, while the
  depth is measured from the surface drawn over it; in a choppy sea the two
  are apart by the horizontal displacement, an error of the order of the
  wave steepness.
