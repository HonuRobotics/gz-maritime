# gz_wake

The wakes boats leave on the water, for Gazebo Sim: the V of small waves
spreading behind a hull under way, the white water along its sides and
stern, and a trail that fades.

A vehicle that leaves a wake says so with a model plugin, which puts its
hulls on its model. Whatever draws or feels the wakes steps them with the
core in this package: the water surface of `gz_waves_rendering` draws
them, for every camera and the GUI.

## A vehicle that leaves a wake

```xml
<plugin filename="gz-maritime-wake-system" name="gz::sim::maritime::Wake">
  <hull>
    <pose>0 0.25 0 0 0 0</pose>   <!-- the hull's centre at the waterline -->
    <length>1.2</length>          <!-- m -->
    <beam>0.15</beam>             <!-- m -->
  </hull>
  <hull>
    <pose>0 -0.25 0 0 0 0</pose>
    <length>1.2</length><beam>0.15</beam>
  </hull>
</plugin>
```

| Markup | Meaning |
|---|---|
| `<hull>` | An ellipse at the waterline, up to four; a catamaran has two. |
| `<hull>/<pose>` | Its centre at the waterline in the model's frame, its length along x. Only x, y, z and the yaw count. Default the model's origin. |
| `<hull>/<length>`, `<beam>` | Its axes, m, required, positive. |
| `<hull>/<draft>` | The depth of its hollow, m, positive. Leave it out on every hull: the hollows then hold the vehicle's weight (below). |
| `<water_density>` | The water's, kg/m³, default 1025, for the weight. |

A hull with a size that is missing or not positive is reported and left
out, and so are hulls past the fourth, and the hulls without a draft when
others have one; with no hull left, or no mass and no draft, the vehicle
leaves no wake. The plugin puts a `WakeSource` component on the model,
serialized, so a GUI gets it in the scene state.

## The height of the wakes

A hull at rest holds the water down by its weight: the pressure under it,
over its waterplane, adds up to the vehicle's weight. Moving, that pressure
makes the wake (Havelock's model of a ship as a pressure on the water,
1932). So each hull here holds the water down in a hollow, cos² across an
ellipse of its length and beam (a volume of 0.23 × length × beam × depth),
and without a `<draft>` the hollows are as deep as the vehicle's weight
needs: the model's mass, all its links, shared by the hulls' areas, the
same depth for each (`WakeSourceData::Carry`). The plugin says what it
found: the custom USV's two hulls of 1 by 0.15 m hold its 12.1 kg in
hollows 16.8 cm deep at the middle. That is deeper than the hull's 4 cm
draft, which presses evenly over a box; the force is the same, and the
waves longer than the hull, the most of a wake, depend on the force alone.
A `<draft>` sets the depth instead.

The waves the hollows make are the linear theory's: a hollow 1.2 by 0.6 m
and 10 cm deep at 1.6 and 2 m/s (Froude numbers of 0.47 and 0.58) meets the
wave resistance of Havelock's integral to 4 % and 2 %,
`R / ρg = k₀³/2π ∫ |D̂(k₀ sec²θ, θ)|² sec⁵θ dθ`. At a Froude number of 0.35
it comes out 23 % short: the waves of the hull's own size are too short for
cells of 0.15 m. The wakes have not been compared with measured ones.

## How it is computed

`gz::sim::wake::WakeField` is the water around a few hulls, in a square
window, 256 cells of 0.15 m by default (38.4 m). Each hull is a pressure on
the surface that, at rest, holds the water down by its draft. The surface
is integrated exactly in Fourier space, mode by mode, with the dispersion
of deep water, ω² = g k: there is no wave equation to keep stable and no
wave speed to choose, and a moving hull leaves the Kelvin wedge without
being told to. Its half angle is 19.5° at any speed at low Froude numbers,
narrower at high ones (Rabaud and Moisy, 2013), and its transverse waves are
2πU²/g long.

- A hull narrower than three cells is spread over three, holding the same
  volume down, and the cells hold exactly that volume wherever the hull is
  between them, so a hull crossing the grid does not pulse.
- The window is kept as a torus over a grid fixed in the world: world cell
  (I, J) is stored at (I mod N, J mod N). Moving it only clears what comes
  in, and a texture with repeat addressing reads it straight from world
  coordinates. A band of 16 cells at its edge absorbs what reaches it.
- Foam builds along the sides of a hull faster than 0.5 m/s (all of it
  from 1.5 m/s), more aft, in its wash behind the stern (as wide as the
  hull, half its length long), by the metre it travels, so a faster hull
  leaves as much; and where the free waves are steeper than 0.25; it spreads, 0.01 m²/s, so a trail of white water widens as it ages
  (0.3 m in 4 s), and it fades to 1/e in 4 s, a few boat lengths behind a
  small boat, leaving its waves.
- A viscosity of 10⁻⁴ m²/s takes the shortest waves, two cells long, down
  to 1/e in 11 s and leaves the waves of a wake alone.
- The water a hull holds down leaves the window through the sponge, as it
  would into an open sea: the level far from the hulls stays at zero.

`gz::sim::wake::Wakes` steps the wakes of every vehicle in a world. Fed the
vehicles where they are at each update, it steps every field to that time in
fixed steps (1/30 s), each vehicle placed in between on a straight line
between its last two poses, so the wake is the same however often it is fed.
Its velocity is its motion from step to step, smoothed over 0.3 s: a
simulation stepped a frame at a time holds a pose for several updates and
then moves it at once, and the motion between two updates is then nothing
or a burst.
A reset (time going back) clears everything, a pause steps nothing, a gap
steps a second at most and a vehicle that jumps (a second between updates,
or faster than 50 m/s) starts again where it lands. A hull more than half a
metre plus its draft above or below the surface presses on nothing, and one
that comes to the water or leaves it does so over a second. The vehicles
nearest a focus point (a camera) have a field, four by default, centred
three seconds of travel ahead of them; every vehicle keeps a trail, where it
was every half second while faster than 0.5 m/s, the last 64 points.
`Height(point, except)` is what one vehicle would feel of the others'.

## Felt by other boats

`gz::sim::maritime::WakeWaves`, a world plugin in the same library, steps
the wakes on the server for the physics:

```xml
<plugin filename="gz-maritime-wake-system"
        name="gz::sim::maritime::WakeWaves"/>
```

At every step of the wakes it takes the heights stepped to the step before
and starts the next in a thread of its own: the physics feels wakes at most
two steps (1/15 s) old, never waits for them at real time, and the same run
feels the same wakes however fast it runs. Its windows are 256 cells of
0.3 m by default (77 m), so a wake reaches boats a good way off; `<cells>`,
`<cell>`, `<vehicles>` (4, the nearest the middle of the fleet) and
`<water_level>` tune it. It publishes a copy of the heights,
`gz::sim::wake::WakeHeights`, which the server's physics reads by the
world's name (`LatestWakeHeights`): `gz_waves_buoyancy` floats each vehicle
on the waves plus the others' wakes, never its own, whose making is in its
drag. A world on the flat buoyancy feels no wake, as it feels no wave.

A box of 2 by 1 m afloat 3 m off the track of a hull of 1.2 by 0.6 m
passing at 2 m/s heaves 2.2 cm and rolls 0.16 rad (it has no damping); it
lies still without the wake system, and floats as high with it as without
until the wake reaches it.

The heights are the core's: calibrated by the vehicles' weight, checked
against Havelock's theory, not yet against measured wakes.

## Cost

A 256×256 step takes about 1 ms on one core of an Intel Core i7-12700K
(0.99 to 1.08 ms, with other simulations running): two FFTs of 0.25 ms
each (radix 2, each butterfly run along a whole row, which GCC vectorizes
with `-fvect-cost-model=dynamic`; Eigen's took 2 ms), the rest the hulls,
the foam and the sponge. At 30 steps a second that is 3 % of a core per
vehicle under way.

Felt, with four boats under way at 2 m/s by one afloat: at real time, a real
time factor of 1.000 with the wake system and without (20 s each, twice).
Unthrottled, the wakes set the pace: 9 times real time with them, 175
without, the four fields stepped one after the other, about 1 ms each, for
every 1/30 s. A vehicle that has stopped is not stepped once its waves
are under a tenth of a millimetre and its foam is gone, some 35 to 90 s
later.

## Tests

- `wake_core_test`:
  - the FFT against the direct sum, with an even and an odd number of
    stages, and back;
  - settings out of range going back to their defaults;
  - a hull at rest holding its draft and its volume down and leaving the
    water around it flat, and a narrow one holding its volume wherever it
    is between the cells;
  - the Kelvin wedge at 1.2 and 1.6 m/s: a half angle within 2° of 19.5°,
    the same at both speeds, and transverse waves within 2 % of 2πU²/g;
  - nothing wrapping around the window, against a window four times larger
    (5 % of a ring comes back, 52 % without the sponge);
  - moving the window keeping the waves where they are in the world;
  - foam behind a fast hull and not behind a slow one, more aft than
    beside the bow, in the wash behind the stern, whiter with speed up to
    1.5 m/s and no whiter past it, all of it fading to 1/e in its time, a
    trail of it widening by 2Dt, and steep waves breaking where gentle ones
    do not;
  - a hull at rest going quiet; the packed field as a texture reads it;
  - the same wake fed at 30 Hz, 120 Hz and unevenly, and fed a pose held
    for a frame's steps and then moved, every update or some skipped;
    pause, reset and long
    gaps; fields going to the vehicles nearest the focus; only hulls at the
    surface pressing, over a second; what one vehicle feels leaving its own
    out; the trail; a stopped vehicle's foam fading away before its field
    goes quiet; a still vehicle not stepped;
  - the hulls' text form, and what a step costs;
  - hollows holding a vehicle's weight, on the water too, and the wave
    resistance against Havelock's integral at Froude numbers of 0.47 and
    0.58.
- `wake_test`, in a running world: the plugin putting the hulls on the
  model (heading only, bad hulls and those past the fourth left out, hulls
  without a draft holding the vehicle's weight in its water, and a draft
  for some hulls only leaving the others out), a vehicle spawned later, and
  a reset; the wake system publishing heights at
  every step of the wakes, two steps behind at most, a wake behind a moving
  hull that the hull itself does not feel, still water after a reset, and
  the same heights in two runs.
- `wake_core_test` also checks the published heights against the wakes at
  every point, each vehicle left out in turn, and the sharing by world.
- In `gz_waves_buoyancy`, `wake_buoyancy_test`: the box above, rocked, and
  not by its own wake.
