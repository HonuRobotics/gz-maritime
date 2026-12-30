# Fly an X500 mission with ArduPilot

Send the simulated X500 around a square of waypoints and back under
ArduCopter, from a script or from a ground station. It is the same mission
[PX4 flies](mission-x500-px4.md), from the same file.

It starts with the X500 ready to fly under ArduPilot. At the end the quad has
reached all six items of the mission, landed and disarmed.

## Prerequisites

[Fly the X500 with ArduPilot](x500-ardupilot.md):
Gazebo running the `x500_ardupilot` world in one shell and
`ardupilot_sitl.py` in another.

## The mission

`x500_gazebo/missions/x500_square.plan`: take off to 5 m, fly a square
with a side of 10 m (north, then east, then back south, then home), and
land where it took off. It is a [QGroundControl](https://qgroundcontrol.com)
plan file, with its positions around the world's origin.

## From a script

In a third shell, with the workspace and the ArduPilot environment sourced:

```bash
ros2 run x500_gazebo ardupilot_mission.py
```

It uploads the plan, arms the vehicle, puts it in AUTO and follows the
flight:

```
uploaded 6 items from .../missions/x500_square.plan
armed, mission started
     5 s  north    0.0  east   -0.1  up   1.5
  reached item 1 of 6
    10 s  north    1.4  east   -0.0  up   5.2
  reached item 2 of 6
    15 s  north   10.0  east    5.0  up   5.2
  ...
  reached item 6 of 6
reached 6 of 6 items; farthest 13.1 m from the start, highest 5.2 m; landed and disarmed
```

About 40 s. The exit code is 0 when every item was reached and the vehicle
landed and disarmed, so the script can be the check of a longer test.

| | |
|---|---|
| a plan file | flown in place of the packaged one |
| `--instance` | the ArduPilot instance to talk to, as given to `ardupilot_sitl.py` |
| `--timeout` | seconds to let the flight take; 300 by default |
| `--upload-only` | upload and stop, to start the mission yourself |

It needs `pymavlink`, which ArduPilot's Python environment has.

Started right after `ardupilot_sitl.py`, it waits: ArduPilot takes no
mission in its first seconds, and arms some 35 s in.

## From MAVProxy or QGroundControl

With `ardupilot_sitl.py` at its prompt, upload from the third shell with
`ardupilot_mission.py --upload-only`, then at the prompt:

```
mode guided
arm throttle
mode auto
long MAV_CMD_MISSION_START
```

The console follows it: `Mission: 1 Takeoff`, `Reached command #2` and on
to `Mission: 6 Land` and `Disarming motors`.

Or open QGroundControl; the vehicle appears by itself. In the Plan view,
open the plan file and press Upload; back in the Fly view, slide to start
the mission.

```{note}
The mission was tried with the script, not with QGroundControl.
```

## Your own mission

As for PX4: draw it in QGroundControl's Plan view around the vehicle, and
save it. The world's origin is latitude 47.397971, longitude 8.546164; the
ground plane reaches 100 m from it each way. The script flies simple
items: takeoff, waypoints, land.

## Things to know

- **The numbers are 0.2 m high.** ArduPilot counts height from where its
  position estimate started, on the ground, and the quad's origin is 0.2 m
  above its feet: 5 m over the ground reads `up 5.2`.
- **It holds its height in the corners.** Under PX4 the same square swings
  between about 4.2 and 6.3 m at each corner; under ArduCopter it stays at
  5 m.
- **One plan, two dialects.** The script changes two things on the way to
  ArduPilot, and the file stays as QGroundControl wrote it. ArduPilot keeps
  its home in the first place of a mission, so the plan's items go after
  it. And a parameter a command does not use is empty in the plan, which
  PX4 wants and ArduPilot refuses: it is sent as 0.
- **End with a landing.** ArduCopter disarms by itself after one. A mission
  that ends in the air leaves it there, and the script says so.
- **With MAVProxy running** the script talks to ArduPilot's second port
  (TCP 5762, plus 10 for each instance); without it, to the first (5760).

## Troubleshooting

**`no ArduPilot heard on TCP port 5762 or 5760`**: `ardupilot_sitl.py` is
not running, or it runs with another `--instance`.

**`ArduPilot refused to arm`**: its console, or `/tmp/ArduCopter.log`, says
why in a line that starts with `PreArm:`.

**`ArduPilot disarmed without taking off`**: it armed and the mission did
not begin; ArduPilot disarms a vehicle left on the ground for ten seconds.
The console says what it refused.
