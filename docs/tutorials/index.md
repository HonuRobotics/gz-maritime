# Tutorials

Tutorials work through the common activities of simulation users, end to end. Each one:

- starts from a stated point or prerequisite
- provides step-by-step instructions
- ends with an expected result

Start here, in order, from a fresh machine to driving a boat on the ocean:

1. [Set up the workspace](setup.md): the source install, with every repository in one workspace.
2. [First simulation](first-simulation.md): start the ocean, spawn a USV and teleoperate it.
3. [Drive a vehicle from ROS 2](drive-from-ros2.md): a small node of your own that holds the USV on a heading.

Then, in any order:

- [Sensors](sensors/index.md): acoustic (imaging, profiling and sidescan sonar, and a locating pinger) and optical (an underwater camera).
- [Environmental forcing](environment/index.md): customize the sea state, the surface wind and the water current.
- [Worlds and fleets](worlds/index.md): the competition worlds, and several vehicles at once.
- [Autopilots](autopilot/index.md): run a vehicle under ArduPilot or PX4, then fly a waypoint mission.

```{toctree}
:hidden:
:maxdepth: 2

setup
first-simulation
drive-from-ros2
Sensors <sensors/index>
Environmental forcing <environment/index>
Worlds and fleets <worlds/index>
Autopilots <autopilot/index>
```
