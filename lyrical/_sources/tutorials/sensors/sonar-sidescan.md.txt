# Sidescan sonar

See what a sidescan sonar sees from a BlueBoat, and turn its data into a map. It starts from a built workspace ([setup](../setup.md)). At the end you have a sidescan mosaic of a shipwreck.

The sonar's parameters match a Cerulean Omniscan 450 SS. The boat and both surveys are those of [Profiling sonar](sonar-profiling.md): the boat carries both sonars, and each survey gives the data for both.

The sonar model is explained in [Sonar sensors](../../explanation/sonar-sensors.md).

Run everything from `~/maritime_ws`, with the workspace sourced.

## Single pass over the undulating seabed with discrete targets

The boat makes one straight pass over a sandy seabed about 8 m down, past a steel drum under its track, a concrete block 12 m to port and a glass float 10 m to starboard. The scene is drawn in [Profiling sonar](sonar-profiling.md#single-pass-over-the-undulating-seabed-with-discrete-targets).

### Launch

```bash
ros2 launch blueboat_gazebo sim.launch.xml \
  world:=$(ros2 pkg prefix --share gz_sonar)/worlds/sonar_survey.sdf \
  config_file:=$(ros2 pkg prefix --share blueboat_description)/config/blueboat_sonar.yaml \
  x:=-15
```


### Watch the sidescan

| Topic | What it is |
|---|---|
| `/blueboat/sidescan/port/image`, `/blueboat/sidescan/stbd/image` | Each side's line per ping, `marine_acoustic_msgs/ProjectedSonarImage`, levels in dB with time-varied gain |
| `/blueboat/sidescan/port/image/view`, `.../stbd/image/view` | Each side's waterfall, for looking at |

```bash
ros2 run rqt_image_view rqt_image_view /blueboat/sidescan/port/image/view
```

`read_sonar.py` ([Read the sonar in ROS 2](sonar-imaging.md#read-the-sonar-in-ros-2)) also takes a sidescan side. A sidescan side's `ProjectedSonarImage` is one beam of float32 levels in dB.

### Drive the pass

```bash
ros2 run gz_sonar survey_lawnmower.py sonar_survey --x0 -15 --x1 40 --y0 0 --y1 0
```

How the script drives the boat is in [Profiling sonar](sonar-profiling.md#drive-the-pass).

```{figure} ../../how-to/images/sonar-survey-pass.webp
:alt: Animation: above, the Gazebo view of the boat crossing the scene; below, the port waterfall on the left and the starboard waterfall on the right, growing as the boat moves, the block appearing on the port side

The pass from both sides, played at about twice its speed: the boat in Gazebo above, and below it the two waterfalls, port on the left and starboard on the right, newest line at the top.
```

### What to look for

```{figure} ../../how-to/images/sonar-survey-waterfall.png
:alt: The whole sidescan waterfall of the pass: a dark nadir band down the middle that follows the swells, the seabed's swells as broad light and dark bands on each side, the concrete block on the port side at 20 m along track, and the glass float faintly to starboard at 30 m

The sidescan, the whole pass. Nothing returns before the seabed, so the nadir gap down the middle is the seabed's depth under the boat, wider where the water is deeper; the swells show as bands of brighter and darker seabed, brighter where a slope faces the sonar. The drum is under the track, in the nadir gap, where the sidescan cannot see it.
```

```{figure} ../../how-to/images/sonar-survey-targets.png
:alt: Two close-ups of the waterfall: on the port side a bright return at about 14 m slant range with a dark shadow beyond it, and on the starboard side a bright return at about 12.5 m with a small shadow

Close-ups. The concrete block, 12 m to port, returns brightly from the face toward the boat and casts a shadow beyond it. The glass float, 10 m to starboard, returns about as brightly: glass is smooth, and its glint is seen only head on, but a sphere always turns part of its surface head on to the sonar. Its shadow is small.
```

## Map a shipwreck

The mosaic is made from the shipwreck survey in [Profiling sonar](sonar-profiling.md#map-a-shipwreck). Run it as described there; it saves the sidescan lines in the same `survey.npz` as the soundings.

```{figure} ../../how-to/images/sonar-shipwreck-pass.webp
:alt: Animation: above, the Gazebo view of the boat crossing over the wreck; below, the port and starboard waterfalls growing as it goes, the wreck's engine house and its dark shadow scrolling down the starboard side

One line over the wreck, played at about twice its speed: the boat in Gazebo above, and its port (left) and starboard (right) waterfalls below, newest line at the top.
```

### The sidescan mosaic

```bash
ros2 run gz_sonar sidescan_mosaic.py survey.npz mosaic.png
```

`sidescan_mosaic.py` lays each line on the ground with the boat's pose at its time. Each sample's slant range r becomes a ground range sqrt(r² − h²), with the altitude h taken from the line's first seabed return, as a real sidescan's bottom track does, and the sample is laid perpendicular to the heading on its own side. Cells of 0.25 m keep the mean of the samples that fall in them. Lines taken in the turns are left out: laid perpendicular to a heading that is changing, they fan out across the map.

```{figure} ../../how-to/images/sonar-shipwreck-mosaic.png
:alt: Two sidescan mosaics of the wreck side by side: on the left, with true poses, the hull's outline, its hatches and the break between sections sharp, and dark shadows beside the taller stern section; on the right, with pose noise, the same wreck blurred and smeared along the lines

The mosaic around the wreck, with true poses (left) and with 0.5 m of position noise and 2° of heading noise on every line (right).
```

With true poses, the hull's outline, its hatches and the breaks between sections are sharp, and the stern section, which stands about 2 m proud, casts dark shadows away from each line that passed it. The mosaic assumes a flat seabed, as a real one does: anything standing proud is laid down at its slant range, a little toward the track. Over the stern, where a line's first return comes from the wreck rather than the seabed, the altitude changes from line to line and the lines are laid down unevenly. The faint bands across the map are the seams where neighboring lines overlap. With noisy poses, each line is laid a little off, and the wreck blurs along the lines: the hull is still there, the hatches are not.

Next: [Locating pinger](acoustic-pingers.md), or [Add a sonar to your vehicle](../../how-to/sensors/sonar-add.md).
