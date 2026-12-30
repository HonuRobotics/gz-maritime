# Profiling sonar

Survey the seabed from a BlueBoat with a downward looking profiling multibeam sonar, and turn its soundings into a map. It starts from a built workspace ([setup](../setup.md)). At the end you have a point cloud of a shipwreck.

The sonar's parameters match a Cerulean Surveyor 240-16. The boat also carries a sidescan sonar, and one survey gives the data for both; what the sidescan sees is in [Sidescan sonar](sonar-sidescan.md).

There are two parts:

- [Single pass over the undulating seabed with discrete targets](#single-pass-over-the-undulating-seabed-with-discrete-targets): the USV makes one straight pass over a gently undulating sandy seabed about 8 m down, past a steel drum under its track, a concrete block to port and a glass float to starboard.
- [Map a shipwreck](#map-a-shipwreck): a lawnmower survey over a shipwreck, made into a point cloud of the soundings.

The sonar model is explained in [Sonar sensors](../../explanation/sonar-sensors.md).

Run everything from `~/maritime_ws`, with the workspace sourced.

## Single pass over the undulating seabed with discrete targets

```{figure} ../../how-to/images/sonar-survey-scene.svg
:alt: Section and plan views of the survey: a BlueBoat on 8 m of water with a sidescan beam to each side and a downward profiler fan, and a steel drum under the track, a concrete block 12 m to port and a glass float 10 m to starboard

The scene. (a) A section across the track: the sidescan's beam on each side (shaded, its axis dotted 20° down, its lower edge dashed) leaves a nadir gap under the boat, which the profiler's 80° fan of soundings covers; between the two, from about 6.7 to 8 m out, neither reaches the seabed within its −3 dB beam. (b) From above: the track, the sidescan swaths, the profiler's swath and the three targets.
```

```{figure} ../../how-to/images/sonar-survey-gazebo2.png
:alt: Gazebo view from under the water beside the track: the BlueBoat on the surface at the left, and on the seabed the steel drum, the concrete block in the distance and the glass float on the right

The same scene in Gazebo, from a camera under the water beside the track: the boat on the surface, the drum under its track, the block beyond it and the float nearer the camera.
```

### Launch

```bash
ros2 launch blueboat_gazebo sim.launch.xml \
  world:=$(ros2 pkg prefix --share gz_sonar)/worlds/sonar_survey.sdf \
  config_file:=$(ros2 pkg prefix --share blueboat_description)/config/blueboat_sonar.yaml \
  x:=-15
```

The world loads the sonar system and names its seabed; the config fits the sidescan and the profiler under the middle of the boat, and `x:=-15` starts the boat 25 m before the drum.

### Watch the profiler

| Topic | What it is |
|---|---|
| `/blueboat/profiler/detections` | The profiler's soundings, `marine_acoustic_msgs/SonarDetections`: a travel time and an angle each |
| `/blueboat/profiler/detections/points` | The same soundings as a point cloud in the profiler's `_acoustic` frame |

Add a PointCloud2 display of `/blueboat/profiler/detections/points` in RViz with the fixed frame `blueboat/base_link`.

To read the messages themselves, `read_sonar.py` ([Read the sonar in ROS 2](sonar-imaging.md#read-the-sonar-in-ros-2)) also takes the profiler:

```bash
ros2 run kai_sonar_bridge read_sonar.py /blueboat/profiler/detections
```

```text
frame blueboat/profiler_beam_acoustic: 20 soundings, 20 good
    36.1 deg (+ starboard): range 10.46 m, across   6.16 m, depth  8.45 m
```

A sounding is an across-track angle (`rx_angles`, positive to starboard) and a two-way travel time; its range is half the travel time times the sound speed in `ping_info`.

### Drive the pass

```bash
ros2 run gz_sonar survey_lawnmower.py sonar_survey --x0 -15 --x1 40 --y0 0 --y1 0
```

`survey_lawnmower.py` drives the boat along survey lines on its two propellers, holding each line with a heading and cross-track controller; one line, from x = −15 to 40 along y = 0, is this pass, at about 1.8 m/s, and it stops the propellers at the end. Without it, both propellers at the same command (`ros2 topic pub` on `/blueboat/prop_port/cmd` and `/blueboat/prop_stbd/cmd`) also drive the boat straight ahead, but started a moment apart they can leave it a few degrees off its heading, and the targets then appear at slightly different ranges.

### What to look for

```{figure} ../../how-to/images/sonar-survey-soundings.png
:alt: Above, the profiler's soundings from above, colored by height, showing the seabed's swells across a 13 m wide swath; below, the soundings along the track on top of the true seabed, following it and rising over the drum

The profiler's soundings, placed in the world with the boat's pose. They follow the seabed to within 0.1 m (95 % of them), and rise by about 0.6 m, the drum's height, over the drum, the only target under the track.
```

## Map a shipwreck

In this second demo, the same BlueBoat, with both profiling multibeam and sidescan sonars, executes a lawnmower survey over a shallow shipwreck on a flat sandy seabed. One survey gives two maps: a [sidescan mosaic](sonar-sidescan.md#the-sidescan-mosaic) (2D image), which shows the wreck and its shadows, and the profiler's soundings as a 3D point cloud, which gives its shape. Because the simulation knows the wreck's geometry exactly, the maps can be checked against that ground truth, and positioning noise can be added to show how it affects them.

```{figure} ../../design/images/shipwreck_survey.svg
:alt: Line drawing of a survey boat on a line beside a broken wreck on the seabed: below the boat a profiler fan reaching the seabed and the wreck, a shaded sidescan swath to the side, profiler soundings as dots, and the wreck's acoustic shadow on the seabed

The survey, sketched (vertical scale ×2): on each line the profiler's fan sounds a strip under the boat, and the sidescan images a wider swath to each side, in which the wreck casts an acoustic shadow away from the track.
```

```{figure} ../../how-to/images/sonar-shipwreck-gazebo2.png
:alt: Gazebo view from under the water beside the wreck.

The same scene in Gazebo.
```

The wreck, `model://shipwreck` in `gz_sonar`, is a wooden steam barge modeled on the [Monohansett](https://thunderbay.noaa.gov/shipwrecks/monohansett.html) in NOAA's Thunder Bay National Marine Sanctuary in Lake Huron, at its true size (48.8 by 9.1 m) and broken in three sections. It is an authored approximation, not a survey of the real site. Its meshes are its exact ground truth, and `ground_truth/features.yaml` names its features (the boiler, the engine, the mast, the anchor and others) in the model's frame.

The Monohansett was chosen because it is a well-studied shipwreck: it has been surveyed by sonar and by photogrammetry, and the data are public, so the simulated results can be compared with real ones. The model follows NOAA's description and site plan, and the photogrammetry served as a visual reference.

- Real sidescan. The [AI4Shipwrecks](https://arxiv.org/abs/2401.14546) dataset (*Machine Learning for Shipwreck Segmentation from Side Scan Sonar Imagery: Dataset and Benchmark*; data at [Deep Blue](https://doi.org/10.7302/dmf4-x492)) includes the Monohansett: labeled sidescan waterfalls from an Iver3 AUV with an EdgeTech 2205 at about 520 kHz, beside 27 other Thunder Bay wrecks.
- Photogrammetry. Ken Merryman's 3D model, from 1,475 photographs (2021), on [3DShipwrecks](https://3dshipwrecks.org/shipwreck-monohansett/) and [Sketchfab](https://sketchfab.com/3d-models/monohansett-c72d7879931541c4946b1a2b71102b26), gives the wreck's real shape.
- Another simulator. [OceanSim](https://arxiv.org/abs/2503.01074) (*OceanSim: A GPU-Accelerated Underwater Robot Perception Simulation Framework*) uses a reconstruction of the Monohansett as one of its scenes.

The comparison has not been made yet. Two differences matter for it: the real wreck lies in about 5.5 m of water and this world puts it at 8 m, and the real sidescan runs at a higher frequency and from an AUV rather than a surface boat. The datasets are linked, not copied into this repository: their licenses permit use, but not all of them permit redistribution.

### Launch

```bash
ros2 launch blueboat_gazebo sim.launch.xml \
  world:=$(ros2 pkg prefix --share gz_sonar)/worlds/sonar_shipwreck.sdf \
  config_file:=$(ros2 pkg prefix --share blueboat_description)/config/blueboat_sonar.yaml \
  x:=-45 y:=-30
```

The boat starts at the corner of the survey area, south-west of the wreck.

### Survey and record

In one terminal, record; in another, drive (the topics are those of the pass):

```bash
ros2 run gz_sonar record_survey.py sonar_shipwreck survey.npz 900
```

```bash
ros2 run gz_sonar survey_lawnmower.py sonar_shipwreck \
  --x0 -40 --x1 45 --y0 -30 --y1 40 --spacing 10
```

`survey_lawnmower.py` runs eight lines along x, 10 m apart, from y = −30 to 40, holding each with a heading and cross-track controller and turning at the ends. At about 1.8 m/s the survey takes about 8 minutes of sim time. `record_survey.py` saves every sidescan line, every ping of soundings and the boat's pose, each with its sim time; stop it with Ctrl-C once the survey is done, and it saves what it has.

The pose here is the simulation's true pose, which a real survey does not have. Both mapping scripts take `--pose-noise` (meters) and `--heading-noise` (degrees) to perturb it, as an imperfect navigation solution would.

### The soundings as a point cloud

```bash
ros2 run gz_sonar soundings_cloud.py survey.npz cloud.ply
```

`soundings_cloud.py` turns each good sounding, a two-way travel time and an angle in the profiler's fan, into a range along that angle, and places it in the world through the profiler's mount on the boat and the boat's pose at the ping. It writes an ASCII PLY, which any point cloud tool reads, and a plan view colored by height.

```{figure} ../../how-to/images/sonar-shipwreck-soundings.png
:alt: Plan view of the soundings around the wreck, colored by height: the open seabed dark at 8 m, the long low forward hull a little lighter, and the intact stern section and the mast standing up in green and yellow

The soundings around the wreck, colored by height: 92,220 points for the whole survey. The forward hull stands a little above the seabed, the stern section about 2 m, and the mast highest of all.
```

Next: [Sidescan sonar](sonar-sidescan.md), from the same survey.
