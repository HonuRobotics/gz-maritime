# Fly the X500 with ArduPilot

Take off, hold, turn and land the simulated X500 under ArduCopter, to
confirm that the autopilot and the model work together.

## Prerequisites

[Set up ArduPilot SITL](ardupilot-setup.md).

## Steps

Two shells. Both need the workspace and then the ArduPilot environment, in
that order:

```bash
source ~/maritime_ws/install/setup.bash
source ~/maritime_ws/thirdparty/setup-ardupilot.sh
```

First, the simulation:

```bash
gz sim -r $(ros2 pkg prefix --share x500_gazebo)/worlds/x500_ardupilot.sdf
```

The quad sits on its landing gear and nothing moves. Until ArduPilot
starts, Gazebo runs slower than real time, between two thirds and four
fifths of it on the computers this was tried on: the model's plugin waits a
moment for the autopilot at every step.

Then the autopilot:

```bash
ros2 run x500_gazebo ardupilot_sitl.py --console --map
```

It builds ArduCopter if it needs to, starts it, and leaves you at
MAVProxy's prompt, with a console and a map in windows of their own. In
the console, wait for:

```
EKF3 IMU0 origin set
```

about 25 s after the start, and ten seconds more. Then, at the prompt:

```
mode guided
arm throttle
takeoff 5
```

| Command | Expected |
|---|---|
| `mode guided` | `GUIDED>` at the prompt |
| `arm throttle` | `Arming motors`, then `ARMED`; the rotors spin slowly |
| `takeoff 5` | `Taking off to 5.0 meters`; the quad climbs to 5 m and holds there within a few centimetres, level within half a degree |
| `setyaw 90 30 1` | `CONDITION_YAW: ACCEPTED`; it turns a quarter turn to the right, from east to south, and stays at 5 m |
| `setyaw 90 30 0` | it turns back to the left, to face east again |
| `mode land` | it comes down where it is; `Disarming motors`, then `DISARMED`, and the rotors stop |

`setyaw` takes an angle in degrees, a speed in degrees a second, and 1 for
an angle from where the quad faces or 0 for a compass heading.

To see what ArduPilot commands a motor, in a third shell:

```bash
gz topic -e -t /x500/rotor_0/cmd
```

One speed in rad/s: 100 when armed on the ground and about 685 in hover,
of the 1000 the motors can do. `rotor_1` to `rotor_3` are the
others.

## With a ground station

[QGroundControl](https://qgroundcontrol.com) connects by itself to an
ArduPilot on the same computer: open it at any point and the vehicle
appears on the map, in Zurich, where the world has its origin. Take off
and land from its toolbar.

```{note}
The pages here were tried without QGroundControl, with the commands above.
```

## Things to know

- **Start Gazebo first, in a shell with the ArduPilot environment.** The
  model loads `ArduPilotPlugin` from it. Without the plugin the world
  loads, says `Failed to load system plugin [ArduPilotPlugin]`, and the
  quad never answers the autopilot.
- **The simulation follows the autopilot.** Once ArduPilot has connected,
  Gazebo waits for it at every step: stop ArduPilot and Gazebo's clock
  stops with it; start it again and it goes on.
- **Parameters start from the files each time.** ArduPilot's own for a
  simulated copter, then `params/x500_ardupilot.params`. What you change at
  the prompt lasts until you stop; `--keep-params` keeps it for the next
  start.
- **It arms only when it is ready.** `arm throttle` too early is refused,
  with the reason, such as `Arm: Gyros inconsistent`. Wait a few seconds
  and type it again.
- **A ground station hears it on UDP 14550**, where MAVProxy sends on.
- **The motors listen to ArduPilot alone here.** A command on
  `/x500/command/motor_speed` is not heard in this model.
- **PX4 is a different model and world.** See [PX4 or ArduPilot](x500-px4-or-ardupilot.md).

## What `ardupilot_sitl.py` does

It runs ArduPilot's `sim_vehicle.py`; `--print` shows the command without
running it:

```
sim_vehicle.py -v ArduCopter -f quad --model JSON -I 0 -l 47.397971,8.546164,0,90 \
  --add-param-file=<ardupilot>/Tools/autotest/default_params/copter.parm \
  --add-param-file=<share>/params/x500_ardupilot.params -w
```

- `--model JSON` is the interface the model's `ArduPilotPlugin` speaks.
  Without it ArduPilot flies a quad of its own and ignores Gazebo.
- The two files are loaded in that order, and the last one wins.
- `-l` is where the worlds here are, and the way the quad faces: east.
- `-w` starts from the files, not from what the last run saved.

| Option | For |
|---|---|
| `--instance N` | a second vehicle: ArduPilot's ports move by 10 for each |
| `--params FILE` | another parameters file in place of the packaged one |
| `--home LAT,LON,ALT,HEADING` | another place on the Earth |
| `--keep-params` | leave out `-w` |
| `--ardupilot-dir DIR` | an ArduPilot checkout other than `$ARDUPILOT_DIR` |

Anything else goes to `sim_vehicle.py` as it is: `--console`, `--map`,
`--no-mavproxy`.

## Troubleshooting

**`No JSON sensor message received, resending servos`, over and over**:
ArduPilot hears nothing from Gazebo. Gazebo is not running, or it was
started in a shell without `setup-ardupilot.sh` and has no
`ArduPilotPlugin`.

**`Failed to load system plugin [x500-motor-command-bridge-system]` in
Gazebo**: the workspace was not sourced, or was sourced after
`setup-ardupilot.sh` in a way that lost its part of
`GZ_SIM_SYSTEM_PLUGIN_PATH`. Source the workspace first.

**It arms and the rotors do not turn**: the bridge is not loaded; see the
line above. ArduPilot keeps publishing either way.

**`ArduPilot not found`**: `ARDUPILOT_DIR` is not set in this shell.
