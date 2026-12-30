# Imaging sonar

See what a forward-looking imaging sonar sees from an ROV, and read its data in ROS 2. It starts from a built workspace ([setup](../setup.md)). At the end, four targets on the seabed show in the sonar's fan, and slide across it as the ROV turns.

A BlueROV2 with a Sonoptix ECHO hovers 2.5 m above a sandy seabed, with a glass float, a steel cylinder, a concrete block and a tire ahead of it. The model behind the sonar is explained in [Sonar sensors](../../explanation/sonar-sensors.md).

```{figure} ../../how-to/images/sonar-imaging-scene.svg
:alt: Side and plan views of the scene: a BlueROV2 2.5 m down with its imaging sonar pitched 15° down, the 120° × 20° beam out to 15 m, and a glass float, steel cylinder, concrete block and tire on the seabed 6.5 to 9.5 m ahead

The scene. (a) From the side: the sonar's 20° beam, pitched down 15°, meets the seabed from 6.2 m slant range, and the seabed shows faintly from 3.7 m, below the beam's edge. (b) From above: the 120° fan and the four targets in it; the flag is transparent to the sonar.
```

```{figure} ../../how-to/images/sonar-imaging-gazebo2.png
:alt: Gazebo view from behind and to the side of the ROV

The same scene in Gazebo, from a camera behind the ROV.
```

Run everything from `~/maritime_ws`, with the workspace sourced.

## Launch

```bash
ros2 launch bluerov2_gazebo sim.launch.xml \
  world:=$(ros2 pkg prefix --share gz_sonar)/worlds/sonar_imaging.sdf \
  config_file:=$(ros2 pkg prefix --share bluerov2_description)/config/bluerov2_sonar.yaml
```

The world loads the sonar system and names its seabed; the config fits the ECHO looking forward, pitched down 15°, with a 15 m range.

## Watch the sonar

```bash
ros2 run rqt_image_view rqt_image_view /bluerov2/sonar_forward/image/view
```

`/view` is the sonar's frame drawn as the fan it covers, forward up, for looking at; the sonar data itself is `/bluerov2/sonar_forward/image`, a `marine_acoustic_msgs/ProjectedSonarImage`.

```{figure} ../../how-to/images/sonar-imaging.png
:alt: Sonar fan: seabed from about 4 m, with the targets as small highlights and shadows near the middle

The fan, forward up: nothing close in, then the seabed from about 4 m, where the rays first reach it below the vertical beam's edge, and the four targets as bright returns, each with a shadow behind it. The time-varied gain lifts the near seabed, so the beam's edge shows little in the image.
```

## Read the sonar in ROS 2

The sonar data is the `marine_acoustic_msgs/ProjectedSonarImage` on `/bluerov2/sonar_forward/image`, published by `kai_sonar_bridge` with a reliable QoS by default (its `reliability` parameter), so both a reliable subscriber (RViz's default) and a best-effort one (the sensor-data QoS, which `read_sonar.py` uses) receive it:

```bash
ros2 topic info /bluerov2/sonar_forward/image
ros2 run kai_sonar_bridge read_sonar.py /bluerov2/sonar_forward/image
```

`read_sonar.py`, in `kai_sonar_bridge/examples`, is a short ROS 2 consumer to start from: it unpacks each ping and prints what it holds. The bridge subscribes to the sonar in Gazebo only while a ROS node subscribes to one of its topics, so the sonar starts pinging when `read_sonar.py` or RViz's view connects and stops when the last one leaves.

```text
frame bluerov2/sonar_forward_acoustic: 256 beams x 768 samples, 0.21 to 14.99 m, uint8; brightest 255.0 at 6.67 m, 12.0 deg to starboard
```

The image is stored range-major, all 256 beams at the first range, then the next, as uint8. Each beam's direction is given in the message's frame, `bluerov2/sonar_forward_acoustic`, which puts Z along the sonar's axis and X up, as `ProjectedSonarImage` expects, so a beam's bearing is atan2(−y, z), positive to port. The brightest echo is the glass float's glint, its near face about 6.7 m away at 13° to starboard. In RViz, a TF display shows that frame on the ROV's bow.

## Turn the ROV

```bash
ros2 topic pub /bluerov2/thruster_1/cmd std_msgs/msg/Float64 "data: -0.15" -1 &
ros2 topic pub /bluerov2/thruster_2/cmd std_msgs/msg/Float64 "data: 0.15" -1 &
ros2 topic pub /bluerov2/thruster_3/cmd std_msgs/msg/Float64 "data: 0.15" -1 &
ros2 topic pub /bluerov2/thruster_4/cmd std_msgs/msg/Float64 "data: -0.15" -1 &
```

A turn to port, so the targets slide across the fan and out of it; publish `data: 0.0` to the same four to stop.

```{figure} ../../how-to/images/sonar-imaging-turn.webp
:alt: Animation, side by side: on the left the Gazebo view of the ROV turning to port, on the right its sonar fan, where the targets and their shadows slide to starboard and leave the fan

The turn from both sides: the ROV in Gazebo on the left, its sonar fan on the right, played at about half speed. As the ROV turns to port, the targets slide to starboard across the fan and out of it.
```

Next: [Profiling sonar](sonar-profiling.md).
