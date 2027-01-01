# Locating pinger

Watch a boat find a buoy by the sound of its acoustic pinger, read what its receiver hears, and switch which buoy pings. It starts from [First simulation](../first-simulation.md).

At the end the boat has turned from the green buoy to the red one, and Gazebo draws each pinger's max range, its pings and the bearings the boats heard.

RoboNation courses hide acoustic pingers under buoys: a RobotX, RoboBoat or
RoboSub vehicle listens with a hydrophone array and works out which buoy
pings. The simulation uses a simple ray model, enough to exercise the autonomy; its assumptions are in [What the model assumes](../../explanation/locator-pinger.md#what-the-model-assumes).

Every world in `kai_gazebo` runs the locator pinger system, silent until a pinger shows up.
`marina_bay.sdf` and `marina_bay_lite.sdf` have the two pingers of the
RobotX 2026 survey task on course B, and `acoustic_demo.sdf` is a world
built to try them.

## Run the demo

```bash
ros2 launch kai_custom_vehicle acoustic_demo.launch.xml
```

The open water world with three moored buoys:

| Buoy | Where | Pinger |
|---|---|---|
| green | (40, 15) | `pinger_green`, 30 kHz, pinging |
| red | (40, -15) | `pinger_red`, 30 kHz, silent |
| yellow | (-30, 30) | `pinger_yellow`, 37 kHz, a decoy |

Two custom USVs, each with a receiver tuned to 30 kHz. `custom_usv` starts
at the origin and homes on what it hears (`pinger_homing.py`); `boat_b`, at
(-10, -20), only listens. Neither hears the yellow decoy. `homing:=false`,
`listener:=false` and `gazebo_gui:=false` turn the pieces off.

The same demo runs on the RobotX 2026 course, course B of Marina Bay, whose
two survey pingers sit about 35 m out from the course's start point:

```bash
ros2 launch kai_custom_vehicle acoustic_demo.launch.xml world:=marina_bay.sdf \
    x:=-15 y:=-8 yaw:=0.55 listener_x:=15 listener_y:=-28 listener_yaw:=0.55
```

Watch what a boat hears, and the ground truth:

```bash
ros2 topic echo /custom_usv/acoustic_receiver
ros2 topic echo /world/default/locator_pinger/pingers
```

Switch the course pinger, and `custom_usv` turns for the red buoy:

```bash
ros2 topic pub -1 /world/default/locator_pinger/pinger_green/set ros_gz_interfaces/msg/ParamVec \
  "{params: [{name: active, value: {type: 1, bool_value: false}}]}"
ros2 topic pub -1 /world/default/locator_pinger/pinger_red/set ros_gz_interfaces/msg/ParamVec \
  "{params: [{name: active, value: {type: 1, bool_value: true}}]}"
```

## See them in the GUI

Every world in `kai_gazebo` docks a **Locator pingers** panel on the right of the Gazebo GUI.
It lists the pingers, each with a switch to turn it on or off, and the
receivers, each with its last reading and a field to retune it in kHz. It
draws, each with its own check box:

- **Max range:** where each pinger's max range meets the water, gray and dashed
  when the pinger is off, and a lighter dashed ring inside it where the
  receivers start to lose pings;
- **Pings spreading:** a ring per ping, slowed down 50 times by default so
  the eye can follow it;
- **Bearings heard:** a ray from each receiver along the bearing it last
  reported, from where the receiver was when it heard it, so the ray stays
  on the pinger while the boat turns; red when the reading was invalid.

To draw them at a depth, or as spheres in 3D, see [GUI panels](../../reference/gui-panels.md#acoustic-pingers).

Colors go with frequency, from orange at 25 kHz to violet at 40 kHz, so the
37 kHz decoy is a different color from the course pingers. The demo world
draws all three; every other `kai_gazebo` world starts with the drawing off. The
drawings are the GUI's only: a camera on a vehicle does not see them.

To put a pinger in your own world or a receiver on your own vehicle, see [Add an acoustic pinger and a receiver](../../how-to/sensors/acoustic-pingers.md). How this differs from VRX is in [Coming from VRX](../../explanation/locator-pinger.md#coming-from-vrx).
