# Tutorials

Tutorials work through the things people do with the simulator, end to end: each starts from a stated point, runs what the project ships, and ends with a result you can see.

Start here, in order, from a fresh machine to driving a boat on the ocean:

1. [Set up the workspace](setup.md): the source install, with every repository in one workspace.
2. [First simulation](first-simulation.md): start the ocean, put a boat on it, and drive it.

Then, in any order:

- [Sensors](sensors/index.md): imaging sonar from an ROV, a sonar survey from a boat, and finding an acoustic pinger.
- [Change and see the wind and the current](environment/wind-and-current.md): steer the conditions while the simulation runs.
- [Worlds and fleets](worlds/index.md): the competition sites, the pool, and several vehicles at once.
- [Your own vehicle](own-vehicle/index.md): put a vehicle on the ocean, from its description to floating, thrusters and sensors, with the custom USV as the example. Follow these in order.
- [Autopilots](autopilot/index.md): run a vehicle under ArduPilot or PX4, then fly a waypoint mission.

```{toctree}
:hidden:
:maxdepth: 2

setup
first-simulation
Sensors <sensors/index>
environment/wind-and-current
Worlds and fleets <worlds/index>
Your own vehicle <own-vehicle/index>
Autopilots <autopilot/index>
```
