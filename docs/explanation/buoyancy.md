# Buoyancy

A vehicle floats by the collision shapes it marks as displacing water
([Floating vehicles the world doesn't know](world-and-vehicle.md#floating-vehicles-the-world-doesnt-know)).
By default the water they displace ends at the flat water level. A world can
run a second model instead, in which the water ends at the wave surface.

## Buoyancy that follows the waves

Vehicles float on the flat water level by default, and the drawn waves pass
through their hulls ([Waves and physics today](waves.md#waves-and-physics-today)).
[`gz_waves_buoyancy`](https://github.com/HonuRobotics/gz-maritime/tree/lyrical/gz_waves_buoyancy) couples buoyancy to the waves, as a separate consumer of
the wave field that a world runs instead of the flat buoyancy. How it meets
each point:

- **A local water surface per collision shape.** It samples the height of the
  drawn surface at each shape's center and at the ends of its footprint, fits
  a plane, and measures the volume under that plane instead of under z = 0.
- **Long hulls.** One plane per shape is only good when the shape is short
  compared to the wavelength; the plane averages a shorter chop, and a long
  hull is better split into segments.
- **Update rate.** The wave field updates at `<update_rate>` (30 Hz in
  `open_water.sdf`), slower than physics (250 Hz). Advancing it every step
  costs about four times the run time and changes the motion by nothing
  measurable, so the buoyancy reads the field as last advanced. A world that
  wants smoother forces sets `<update_rate>0</update_rate>` on the wave
  system.
- **Choppy seas.** The high-fidelity sea also moves the surface sideways;
  `waves::SurfaceHeight` undoes that displacement to find the height of the
  surface as drawn.
- **Hydrostatic only.** The water pushes straight up with the weight
  displaced: no pressure change with depth under the wave, no horizontal wave
  force. A vehicle's [Hydrodynamics plugin](hydrodynamics.md#damping-against-the-water) does add drag from the waves' water velocity.
