# Tutorials

Tutorials work through the common activities of a simulation users, end to end:

- each starts from a stated point or prereq
- provides step-by-step instructions and 
- ends with an expected result

Start here, in order, from a fresh machine to driving a boat on the ocean:

1. [Set up the workspace](setup.md): the source install, with every repository in one workspace.
2. [First simulation](first-simulation.md): start the ocean, spawn a USV and teleoperate the vessel motion
Then, in any order:

- [Sensors](sensors/index.md): imaging sonar from an ROV, a sonar survey from a boat, finding an acoustic pinger, and seeing through the water.
- [Environmental forcing](environment/wind-and-current.md): customize survace wind and water current environmnetal effects. % CLAUDE: Should we have one here for changing the sea state (wave field)
- [Worlds and fleets](worlds/index.md): the competition sites, the pool, and several vehicles at once.
- [Autopilots](autopilot/index.md): run a vehicle under ArduPilot or PX4, then fly a waypoint mission.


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
