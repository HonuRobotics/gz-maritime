# Autopilots in the loop

An autopilot runs here as software in the loop (SITL): the flight code of the real vehicle, built as a program for the PC, commands the motors of the simulated one. The BlueBoat and the BlueROV2 run under ArduPilot, and the X500 under PX4 or ArduPilot.

For the BlueBoat and the BlueROV2, the aim is closed-loop behavior that mimics the real vehicle's, not an optimized controller. ArduPilot reads only an IMU and the model's pose from Gazebo, and simulates its other sensors itself; PX4 reads its sensors from Gazebo.

The design is in the SITL specs for the [BlueBoat and BlueROV2](https://honurobotics.github.io/bluerobotics_models/lyrical/design/specs/SITL_SPEC.html), and for the X500 under [PX4](https://honurobotics.github.io/holybro_models/lyrical/design/px4-sitl-spec.html) and [ArduPilot](https://honurobotics.github.io/holybro_models/lyrical/design/ardupilot-sitl-spec.html).

## PX4 or ArduPilot

The X500 flies without an autopilot, from ROS 2, and under either of two:
[PX4](https://px4.io) and [ArduPilot](https://ardupilot.org). Both are
optional, both can be installed on one computer, and neither changes the
default model.

| | PX4 | ArduPilot |
|---|---|---|
| Flight code | PX4 `v1.18.0` | ArduCopter 4.7.1 |
| Set it up | [Set up PX4 SITL](../how-to/autopilot/px4-setup.md) | [Set up ArduPilot SITL](../how-to/autopilot/ardupilot-setup.md) |
| First flight | [Fly the X500 with PX4](../tutorials/autopilot/x500-px4.md) | [Fly the X500 with ArduPilot](../tutorials/autopilot/x500-ardupilot.md) |
| Added to Gazebo | nothing: PX4 connects to the simulation | a plugin, `ArduPilotPlugin` |
| Model | `model://x500_with_px4` | `model://x500_with_ardupilot` |
| Generate one | `configure_vehicle.py --px4 --world <world>` | `configure_vehicle.py --ardupilot` |
| World | `x500_px4.sdf`, 4 ms step | `x500_ardupilot.sdf`, 1 ms step |
| Parameters | `params/x500_px4.params` | `params/x500_ardupilot.params` |
| Start it | `px4_sitl.py` | `ardupilot_sitl.py` |
| With the launch | | `sim.launch.xml ardupilot:=true` ([page](../how-to/autopilot/ardupilot-launch.md)) |
| Reads from Gazebo | an IMU, a barometer, a compass and a GPS of its own | an IMU and the model's pose; the rest it simulates itself |
| Tied to the world's name | yes: the name is in its sensor topics | no |
| Ground station port | UDP 14550 | UDP 14550 |

### What they share

The airframe, the motors and their constants, the ROS 2 sensors and their
topics. Whichever flies it, it is the same vehicle.

### Constraints

- **One autopilot a model.** Both would command the same four motors, so a
  model is generated for PX4, for ArduPilot or for neither. Asking for both
  is an error.
- **One of each in one world** works: see
  [ArduPilot with the launch](../how-to/autopilot/ardupilot-launch.md#one-of-each-autopilot).
- **The model's sensors and ArduPilot.** A change to the model's GPS,
  barometer or compass reaches ROS 2 and PX4, not ArduPilot, which makes
  its own from where the model is.

## What a run in simulation shows

The [waypoint mission for BlueBoat](../tutorials/autopilot/mission-blueboat.md) runs in ArduRover's `AUTO` mode.

`AUTO` is the layer above the stabilization layer exercised in [Tuning of closed-loop response](https://honurobotics.github.io/bluerobotics_models/lyrical/how-to/tune-sitl-boat.html). The waypoint navigator produces a speed and a turn rate, and those go to the same `ATC_SPEED_*` and `ATC_STR_RAT_*` loops. Two things are new. One is the heading controller `ATC_STR_ANG_P`, which the boat reaches when it pivots at a waypoint. The other is the waypoint navigation parameters (`WP_*`, `WP_PIVOT_*`, `PSC_*`), all at Blue Robotics' shipped values.

The controller stack can obviously be optimized - as it always can.  However, that is not the point.  The goal is a "digital cousin", simulated closed-loop dynamics that mimic the actual vessel with the SITL Ardu controller and guidance running.   Because the closed-loop behavior is similar to that of the hardware, and SITL uses that real-time code and parameter set, we have reasonable confidence that any modifications to the controller in sim, can be evaluated in sim and then seamlessly transitioned to hardware.

## Why ArduPilot's Python packages go in a venv

On Ubuntu 24.04 and later, ArduPilot's prerequisites installer, run in [Set up ArduPilot SITL](../how-to/autopilot/ardupilot-setup.md#build-the-ardupilot-firmware), puts its Python dependencies into a virtual environment at `~/venv-ardupilot` rather than into the system Python. The system Python is externally managed, so `pip install` into it is refused without `--break-system-packages`; and ArduPilot pins `empy==3.3.4` while ROS 2's `ament` uses empy 4.x, so installing their list system-wide would break colcon in a way that is unpleasant to diagnose.

The venv is created with `--system-site-packages`, so ROS stays visible from inside it. Activate it before `waf` and before `sim_vehicle.py`: a build outside it fails on a missing `pexpect` import.

Left to itself the script creates `~/venv-ardupilot`, but it looks in the ArduPilot checkout first: if `venv-ardupilot`, `venv` or `.venv` already exists there it uses that instead. Creating it in the checkout is worth the extra line. It keeps the venv beside the source it belongs to rather than loose in a home directory that, under drydock, is shared with the host and already full of things that are not container-specific.
