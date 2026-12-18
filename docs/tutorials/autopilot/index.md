# Autopilots

Optional. Every vehicle here is driven from ROS 2 without an autopilot; these tutorials run one under the same flight code the real vehicle runs.

## ArduPilot

One installation serves the BlueBoat, the BlueROV2 and the X500.

1. [Set up ArduPilot SITL](ardupilot-setup.md)
2. Then any of:
   - [Drive the BlueBoat with ArduRover](blueboat-ardurover.md)
   - [Dive the BlueROV2 with ArduSub](bluerov2-ardusub.md)
   - [Fly the X500 with ArduPilot](x500-ardupilot.md)

## PX4

For the X500.

1. [Set up PX4 SITL](px4-setup.md)
2. [Fly the X500 with PX4](x500-px4.md)

[PX4 or ArduPilot](x500-px4-or-ardupilot.md) compares the two for the X500.

## Missions

After a first run, fly a waypoint mission.

- [Waypoint mission for BlueBoat](mission-blueboat.md)
- [Fly a mission with ArduPilot](mission-x500-ardupilot.md) (X500)
- [Fly a mission with PX4](mission-x500-px4.md) (X500)

To start ArduCopter from the project's launch file instead, see [ArduPilot with the launch](../../how-to/ardupilot-launch.md).

```{toctree}
:hidden:
:maxdepth: 1

ardupilot-setup
blueboat-ardurover
bluerov2-ardusub
x500-ardupilot
px4-setup
x500-px4
x500-px4-or-ardupilot
mission-blueboat
mission-x500-ardupilot
mission-x500-px4
```
