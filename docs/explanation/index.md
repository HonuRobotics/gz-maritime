# Explanation

These are typically technical notes intended to clarify how a part of the simulation works and why it is built the way it is.  Each page gives the approach and points to the design document or the code for the detail.

- [The world and the vehicle](world-and-vehicle.md): what a world provides, what a vehicle brings, and how a vehicle floats in a world.
- [Waves](waves.md): one wave field shared by physics, the renderer and future sensors.
- [Buoyancy](buoyancy.md): flat water, and buoyancy that follows the waves.
- [Hydrodynamics](hydrodynamics.md): damping, where the drag acts, and added mass.
- [Underwater optics and cameras](optics.md): seeing through the water.
- [Sonar](sonar.md): one engine for imaging, profiling and sidescan sonar.
- [Sonar performance](sonar-performance.md): how much a sonar slows a world.
- [Acoustic locator beacons](locator-beacon.md), for example the Benthos ALP-365: pingers in the world, receivers on vehicles.
- [Wind and current](wind-and-current.md): the fields a world carries, and how they push a vehicle.
- [Autopilots](autopilots.md): PX4 and ArduPilot in the loop, and what a run in simulation shows.

How the BlueBoat and BlueROV2 are assembled from parts, and how they keep their floating volume on a link of its own, is explained in the [bluerobotics_models design pages](https://honurobotics.github.io/bluerobotics_models/lyrical/design/index.html).

```{toctree}
:hidden:
:maxdepth: 1

world-and-vehicle
waves
buoyancy
hydrodynamics
optics
sonar
sonar-performance
locator-beacon
wind-and-current
autopilots
```
