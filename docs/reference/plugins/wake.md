# Wake

## Wake markup

A vehicle that leaves a wake on the water carries the wake system,
`gz-maritime-wake-system`, in its model, with its hulls at the waterline.

```xml
<plugin filename="gz-maritime-wake-system"
        name="gz::sim::maritime::Wake">
  <hull>
    <pose>0 0.25 0.02 0 0 0</pose>
    <length>1.2</length>
    <beam>0.15</beam>
  </hull>
</plugin>
```

- `<hull>` is an ellipse at the waterline, up to four; a catamaran has two.
- `<pose>` sets its centre at the waterline in the model's frame, its length along x. Only x, y, z and the yaw count.
- `<length>` and `<beam>` set its axes, in metres.
- `<draft>` sets the depth of its hollow, in metres. Leave it out on every hull and the hollows hold the vehicle's weight, its model's mass.
- `<water_density>` sets the water's density, for the weight.

Every element, with units and defaults, is documented in the source, in [`Wake.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_wake/src/systems/Wake.hh).

A hull with a size that is missing or not positive is an error that names
it, and it is left out; so are hulls past the fourth, and the hulls without
a draft when others have one. With no hull left, or no mass and no draft,
the vehicle leaves no wake. How the wakes are computed is in the
[gz_wake README](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_wake/README.md).

## Drawing the wakes

The water draws the wakes of the vehicles that leave one: their waves tilt
the surface and their foam whitens it, for the four vehicles nearest the
camera, on either wave engine and under any shelter. A `<wake>` in the
water's plugin tunes them.

```xml
<wake>
  <foam>0.5</foam>
  <vehicles>4</vehicles>
  <foam_time>4</foam_time>
</wake>
```

- `<enabled>` draws the wakes or not.
- `<foam>` sets how white their foam is drawn, 0 to 1.
- `<vehicles>` sets how many vehicles' wakes are drawn, nearest the camera first, 1 to 4.
- `<foam_time>` sets the seconds for their foam to fade to 1/e.
- `<synchronous>` makes every step wait for the wakes. For a simulation much faster than real time, such as a test or a film made a frame at a time, which would otherwise outrun them.

Every element, with defaults, is documented in the source, in [`WaterVisual.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_waves_rendering/src/systems/WaterVisual.hh).

The wakes are stepped in a thread of their own, off the simulation and
the render threads; they do not move the water the vehicles float on.

## Feeling the wakes

Other boats feel the wakes in a world that floats them on the waves
(`gz-maritime-wave-buoyancy-system`) and runs the wake system's world
plugin, `gz::sim::maritime::WakeWaves`, from the same library.

```xml
<plugin filename="gz-maritime-wake-system"
        name="gz::sim::maritime::WakeWaves">
  <cells>256</cells>
  <cell>0.3</cell>
  <vehicles>4</vehicles>
</plugin>
```

- `<cells>` and `<cell>` set each vehicle's window: the cells per side, a power of two, and their side in metres. The default is 77 m, wider and coarser than the one drawn. Waves shorter than two cells, the wake of a boat slower than 1 m/s with the defaults, are not felt.
- `<vehicles>` sets how many vehicles' wakes are stepped, 1 to 8: the nearest the middle of the fleet.
- `<water_level>` sets the height of the water, in metres. A hull more than half a metre and its draft above or below it makes no wake.

Every element, with units and defaults, is documented in the source, in [`WakeWaves.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_wake/src/systems/WakeWaves.hh).

Each vehicle floats on the waves and on the others' wakes, not on its own,
whose making is in its drag already: a link's own wake is that of the
nearest model up from it with the wake plugin. A world on the flat buoyancy
(`gz-maritime-buoyancy-system`, every world in `kai_gazebo`) feels no wake,
as it feels no wave.
