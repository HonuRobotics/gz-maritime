# Tutorials

Tutorials work through the things people do with the simulator, end to end: each starts from a stated point, runs what the project ships, and ends with a result.

Start here, in order, from a fresh machine to driving a boat on the ocean:

1. [Set up the workspace](setup.md): the source install, with every repository in one workspace.
2. [First simulation](first-simulation.md): start the ocean, put a boat on it, and drive it.

Then, in any order:

- [Sensors](sensors/index.md): imaging sonar from an ROV, a sonar survey from a boat, finding an acoustic pinger, and seeing through the water.
- [Change and see the wind and the current](environment/wind-and-current.md): steer the conditions while the simulation runs.
- [Worlds and fleets](worlds/index.md): the competition sites, the pool, and several vehicles at once.
- [Autopilots](autopilot/index.md): run a vehicle under ArduPilot or PX4, then fly a waypoint mission.

To put a vehicle of your own on the ocean, go on to [Your own vehicle](../how-to/own-vehicle/index.md) in the How-to guides.

```{toctree}
:hidden:
:maxdepth: 2

setup
first-simulation
Sensors <sensors/index>
environment/wind-and-current
Worlds and fleets <worlds/index>
Autopilots <autopilot/index>
```
