# PX4 or ArduPilot

The X500 flies without an autopilot, from ROS 2, and under either of two:
[PX4](https://px4.io) and [ArduPilot](https://ardupilot.org). Both are
optional, both can be installed on one computer, and neither changes the
default model.

| | PX4 | ArduPilot |
|---|---|---|
| Flight code | PX4 `v1.18.0` | ArduCopter 4.7.1 |
| Set it up | [Set up PX4 SITL](px4-setup.md) | [Set up ArduPilot SITL](ardupilot-setup.md) |
| First flight | [Fly the X500 with PX4](x500-px4.md) | [Fly the X500 with ArduPilot](x500-ardupilot.md) |
| Added to Gazebo | nothing: PX4 connects to the simulation | a plugin, `ArduPilotPlugin` |
| Model | `model://x500_with_px4` | `model://x500_with_ardupilot` |
| Generate one | `configure_vehicle.py --px4 --world <world>` | `configure_vehicle.py --ardupilot` |
| World | `x500_px4.sdf`, 4 ms step | `x500_ardupilot.sdf`, 1 ms step |
| Parameters | `params/x500_px4.params` | `params/x500_ardupilot.params` |
| Start it | `px4_sitl.py` | `ardupilot_sitl.py` |
| With the launch | | `sim.launch.xml ardupilot:=true` ([page](../../how-to/ardupilot-launch.md)) |
| Reads from Gazebo | an IMU, a barometer, a compass and a GPS of its own | an IMU and the model's pose; the rest it simulates itself |
| Tied to the world's name | yes: the name is in its sensor topics | no |
| Ground station port | UDP 14550 | UDP 14550 |

## What they share

The airframe, the motors and their constants, the ROS 2 sensors and their
topics. Whichever flies it, it is the same vehicle.

## What to know

- **One autopilot a model.** Both would command the same four motors, so a
  model is generated for PX4, for ArduPilot or for neither. Asking for both
  is an error.
- **One shell for each.** Each has a Python environment of its own, and a
  shell holds one at a time. Source `setup-px4.sh` in PX4's shells and
  `setup-ardupilot.sh` in ArduPilot's.
- **One ground station port.** Both send to QGroundControl on UDP 14550.
  Flying one of each at once, give one of them another port.
- **One of each in one world** works: see
  [ArduPilot with the launch](../../how-to/ardupilot-launch.md#one-of-each-autopilot).
- **The model's sensors and ArduPilot.** A change to the model's GPS,
  barometer or compass reaches ROS 2 and PX4, not ArduPilot, which makes
  its own from where the model is.
