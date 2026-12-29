# Autopilots

An autopilot, such as ArduPilot or PX4, is a common method of control for the hardware of many of the platforms used in this simulation. These tutorials demonstrate how to integrate autopilot control (software in the loop, SITL) to mimic these autopilot-based solutions.

## ArduPilot

### Setup

One installation serves the BlueBoat USV, the BlueROV2 UUV and the X500 UAV.
[Set up ArduPilot SITL](../../how-to/autopilot/ardupilot-setup.md)

#### Stabilization control with Ardu

Then any of:

   - [Drive the BlueBoat with ArduRover](blueboat-ardurover.md)
   - [Dive the BlueROV2 with ArduSub](bluerov2-ardusub.md)
   - [Fly the X500 with ArduPilot](x500-ardupilot.md)

[ArduPilot with the launch, X500](../../how-to/autopilot/ardupilot-launch.md): to start ArduCopter from the project's launch file.


#### Mission guidance with Ardu

- [Waypoint mission for BlueBoat](mission-blueboat.md)
- [Fly an X500 mission with ArduPilot](mission-x500-ardupilot.md)

```{toctree}
:hidden:
:maxdepth: 1

blueboat-ardurover
bluerov2-ardusub
x500-ardupilot
```

## PX4

For the X500 UAV.

### Setup

1. [Set up PX4 SITL](../../how-to/autopilot/px4-setup.md)

### Stabilization control

2. [Fly the X500 with PX4](x500-px4.md)

[PX4 or ArduPilot](../../explanation/autopilots.md#px4-or-ardupilot) compares the two for the X500.

#### Mission guidance

- [Fly an X500 mission with PX4](mission-x500-px4.md)


```{toctree}
:hidden:
:maxdepth: 1

x500-px4
```




```{toctree}
:hidden:
:maxdepth: 1

mission-blueboat
mission-x500-ardupilot
mission-x500-px4
```
