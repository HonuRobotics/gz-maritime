# Sonar sensors

What a sonar sensor, the sonar world system and the acoustic marks read, and what the sonars publish. How the model works is in [Sonar sensors](../../explanation/sonar-sensors.md).

The parameters are documented in the source: a sensor's in [`SonarSdf.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_sonar/src/systems/SonarSdf.hh), and the world system's and the acoustic marks' in [`Sonar.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_sonar/src/systems/Sonar.hh). This page shows how they are used.

## Sensor

Each sonar is a gz-sensors custom sensor, the pattern `gz_wind`'s anemometer already uses: `<sensor type="custom" gz:type="imaging_sonar">`, `gz:type="sidescan_sonar"` or `gz:type="profiling_sonar"`, with the standard `<update_rate>`, `<topic>` and `<pose>`, and a `<gz:sonar>` block. Every element in the block is optional, and an empty block gives the exemplar for that type:

```xml
<sensor name="sonar_forward" type="custom" gz:type="imaging_sonar">
  <pose>0.2 0 -0.1 0 0.26 0</pose>
  <update_rate>10</update_rate>
  <topic>bluerov2/sonar_forward/image</topic>
  <gz:sonar>
    <frequency>700000</frequency>
    <horizontal_fov>2.094</horizontal_fov>
    <vertical_fov>0.349</vertical_fov>
    <beams>256</beams>
    <beam_width>0.026</beam_width>
    <range><min>0.2</min><max>30</max></range>
    <samples>1024</samples>
    <noise_floor>-140</noise_floor>
  </gz:sonar>
</sensor>
```

The sensor's x axis is the acoustic axis, the direction the sonar looks; the pose points it forward, down or to the side. The fan spans the horizontal field of view about the sensor's z axis and the vertical field of view about its y axis. So the same two parameters describe all three types: an imaging sonar's wide horizontal fan and 20° of elevation, a profiler's 80° across-track fan and 4° along track, and a sidescan's 0.5° along track and 50° of elevation.

A vehicle described by a parts config, as the BlueROV2 and the BlueBoat are, passes a `sonar:` dict on the part's entry into this block, one element per key.

### Parameters

Most sensors set only a few of them:

- `frequency`: a higher frequency gives finer detail and fades sooner with range.
- `horizontal_fov` and `vertical_fov`: the width and thickness of the fan, in radians.
- `beams` and `beam_width`: how the fan is divided, and how sharp each beam is.
- `range` (`min` and `max`): the range window.
- `samples`: the range samples per beam. A longer window with the same samples has coarser range steps.
- `labels`: publishes the [ground truth](#messages), which object each echo came from.

A profiling sonar also has settings for how it finds soundings, such as `detection` and `max_soundings`.

[`SonarSdf.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_sonar/src/systems/SonarSdf.hh) lists every parameter with its unit, its default for each type and the values it allows. [`Config.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_sonar/include/gz/maritime/sonar/Config.hh) says what each does to the data, with typical values.

### Parameters that tune the image

- `noise_floor`: the noise at the receiver. Raising it fills the shadows and shortens the useful range.
- `gain`: a fixed gain keeps the absolute level from ping to ping. `auto` scales each frame by its own echoes, which is easier to look at and erases that level.
- `speckle`: the grain of a real sonar image. Turning it off makes the image easier to read.
- `range` (`max`): a window much longer than the distance to the targets makes them harder to see.

### Advanced parameters

`rays_per_beam`, `elevation_rays`, `elevation_span` and `threads` set how finely the engine samples the scene, not anything about the sonar, and the defaults are chosen for accuracy. Lowering them is the way to buy speed, at the cost of fidelity. `rays_per_beam` is the largest lever. The trade-off of each is in [`SonarSdf.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_sonar/src/systems/SonarSdf.hh), and what a sonar costs is in [Sonar performance](../../explanation/sonar-sensors.md#sonar-performance).

### Limits and errors

The reader is strict. A sensor with a bad value is refused with an error that names it, while the rest of the world runs. Angles are in radians, so a field of view given in degrees is refused. A sonar whose values together ask for too large a fan or camera is refused too, and the error says which limit and which parameters to reduce. An element it does not know is ignored with a warning, since it is most likely a misspelling. The limits are in [`SonarSdf.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_sonar/src/systems/SonarSdf.hh).

## World system

A world system, `gz::sim::maritime::Sonar` in `gz-maritime-sonar-system` (the counterpart of the wind system), owns the water properties and the scene's acoustic defaults described [below](#acoustic-properties-of-the-scene), and drives every sonar sensor in the world, including those on vehicles spawned at run time. It belongs in the `<world>`, once; if a world has sonars but no Sensors system, it warns that nothing will ping. A sonar pings only while something subscribes to its data, labels or water column, as gz-sim's own rendering sensors do; that is gz-transport's report of its subscribers, which can keep one that died without unsubscribing. `<always_ping>` in `<gz:sonar>` makes a sonar ping whether or not anything subscribes, and at debug verbosity each sonar logs when it starts and stops pinging and why. Its `<topic>/enable` service (`gz.msgs.Boolean`) turns it off and on at run time, and `<topic>/set_rate` (a `gz.msgs.Double`) changes its rate; skipped pings keep to the rate grid, so ping numbers stay tied to sim time.

## Acoustic properties of the scene

Nothing has to be marked for the sonar to see it. Every surface gets values from the first of these that sets them:

1. Attributes on the visual the ray hit.
2. Attributes on its model, which apply to all of the model's visuals, so a model of many parts is marked once.
3. The world's `<seabed>` in the sonar system, for the models it names.
4. The world's `<default>` in the sonar system.
5. The built-in default: −20 dB Lambert, no specular term.

So an unmarked model is a plain diffuse scatterer, and marking is only needed for the objects a task depends on: targets, lookalikes, the wreck.

Three kinds of surface return no echo at all: the water surface drawn by `gz_waves_rendering`, which the engine hides from its cameras; the model that carries the sonar, so a hull or mount never echoes into its own sensor; and anything marked `gz:acoustic_transparent="true"`, for visual-only objects such as markers above the water.

```xml
<!-- A hollow glass float: smooth, so weak diffuse scattering and a strong
     specular glint when the sonar looks at it head on. -->
<visual name="float" gz:acoustic_lambert="-30" gz:acoustic_specular="-3"
        gz:acoustic_specular_width="0.07">
  <geometry><sphere><radius>0.2</radius></sphere></geometry>
</visual>

<!-- A course marker that is only for the cameras. -->
<visual name="flag" gz:acoustic_transparent="true">
  ...
</visual>

<!-- In the world: the water, the seabed, and the default for anything unmarked. -->
<plugin filename="gz-maritime-sonar-system" name="gz::sim::maritime::Sonar">
  <temperature>29</temperature>
  <salinity>30</salinity>
  <seabed>
    <model>marina_bay</model>
    <lambert>-27</lambert>
  </seabed>
  <default><lambert>-20</lambert></default>
</plugin>
```

The values are illustrative, not calibrated. The shipped worlds use −27 dB for their sandy seabeds, Mackenzie's figure.

On a visual or a model:

- `gz:acoustic_lambert`: how strongly a rough surface scatters sound back, in dB.
- `gz:acoustic_specular` and `gz:acoustic_specular_width`: the strength (dB) and angular width (radians) of a glint seen head on, as smooth, hard surfaces give ([Jackson and Richardson, High-Frequency Seafloor Acoustics](https://link.springer.com/chapter/10.1007/978-0-387-36945-7_6)).
- `gz:acoustic_transparent`: the sonar does not see this surface.

In the world's sonar system, `<seabed>` and `<default>` set the same acoustic values without the prefix, `<temperature>` and `<salinity>` set the absorption ([Francois and Garrison 1982](https://data-ww3.ifremer.fr/BIB/Francois_Garrison_JASA1982.pdf)), `<sound_speed>` sets range from travel time, and `<seed>` makes a run repeat.

Typical values for rock, sand, glass and metal, with their sources, are on `AcousticProperties` in [`Config.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_sonar/include/gz/maritime/sonar/Config.hh); the units, defaults and limits of the world's settings are in [`Sonar.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_sonar/src/systems/Sonar.hh).

## Messages

| Sonar | ROS 2 message | Notes |
|---|---|---|
| Imaging | `marine_acoustic_msgs/ProjectedSonarImage` | Beam directions, the range of each sample, frequency, sound speed and beam widths, and the uint8 beam × sample data, in one message |
| Profiling | `marine_acoustic_msgs/SonarDetections` | Per sounding: two-way travel time, across-track angle (`rx_angles`), along-track angle (`tx_angles`), intensity and a flag (OK, or rejected by the sonar or by a filter). The arrays can change length from ping to ping, so a variable number of soundings fits. This mirrors the Surveyor's own angle and time-of-flight packet, and leaves the conversion from travel time to range to the team, as on the real sensor |
| Profiling water column (optional) | On `<topic>/water_column`, gz-transport only for now | The thin-fan intensity before bottom detection, as levels in dB, when the sensor sets `<water_column>true</water_column>` |
| Sidescan | `marine_acoustic_msgs/ProjectedSonarImage`, one beam per message | Each side is its own sensor, as each side of the Omniscan's bar is a transducer of its own, and each ping is one beam: its direction, the range of each sample, and the samples as float32 in dB, with time-varied gain for spreading and absorption applied by default, which the gz-transport message carries so it can be removed (see [Sidescan](../../explanation/sonar-sensors.md#sidescan)). `marine_acoustic_msgs` has no sidescan message; using the imaging sonar's message means one consumer path, one conversion and one visualization for both. Nothing in the message marks the values as dB, so that is a documented convention |
| Ground truth (optional) | Per-sample label ids and the name of each, on `<topic>/labels` (gz-transport only for now). One id per model and set of acoustic properties, up to 254 at once; a removed model's ids are reused, lowest first, so read the names with each ping | Never on the sensor topic; an imaging sonar cannot resolve elevation, so 3D points from it would be information the real sensor never gives |

The imaging sonar always publishes an 8-bit beam-by-sample image, as the ECHO delivers it.

Inside Gazebo the sensors publish gz-transport messages of gz-maritime's own, `gz.maritime.sonar.SonarImage`, `SonarDetections` and `SonarLabels`, generated with gz-msgs. `ros_gz_bridge` converts only the DVL message from `marine_acoustic_msgs`, so `kai_sonar_bridge` converts these to `ProjectedSonarImage` and `SonarDetections`.

### The ROS 2 bridge

No sensor publishes a point cloud. RViz has no display for the `marine_acoustic_msgs` types, so `kai_sonar_bridge` also publishes, optionally and for viewing only: the imaging sonar's data drawn as a fan and each sidescan's lines stacked into a scrolling waterfall, both as `sensor_msgs/Image` on `<topic>/view`; and the profiler's soundings as a `sensor_msgs/PointCloud2` on `<topic>/points`, in the soundings' frame, which TF places with the vehicle's pose. These are display aids built from the sensor messages, not sensor outputs. The bridge is lazy, as `ros_gz_bridge` is with `lazy`: it subscribes to a sonar's gz topic only while one of that sonar's ROS topics (the data, the view or the points) has a subscriber, and leaves it when the last one goes, so a running bridge with nobody listening in ROS is not a subscriber and the sonar does not ping for it. It checks its publishers' subscriber counts on a timer, every `subscription_heartbeat` (200 ms by default), which is how long the first ping can wait and the sonar can run on; the count is read directly, so the check does not depend on the middleware delivering matched events. `lazy:=false` subscribes from the start. While subscribed, it converts a ping only when one of its topics has a subscriber, and draws a view only when the view has one. The bridge publishes everything with a reliable QoS by default: a reliable publisher serves both reliable subscribers, as RViz's displays are by default, and best-effort ones, as the sensor-data QoS is, where a best-effort publisher would leave a reliable subscriber with nothing. The `reliability` parameter (`reliable` or `best_effort`) and `depth` change that for the whole bridge, for a lossy link where resending a 270 kB image costs more than losing it; that case is not measured. The launch's arguments are listed by `ros2 launch kai_sonar_bridge sonar_bridge.launch.xml --show-args`. Topics follow the vehicle's part rule, `/<vehicle>/<part name>/image` (for example `/bluerov2/sonar_forward/image`), which keeps one name per instance; the sidescan's two sides add a level, `/<vehicle>/<part>/port/image` and `/stbd/image`, and the profiler publishes `/<vehicle>/<part>/detections`.

### Frames

Images and soundings follow one frame convention. `ProjectedSonarImage` puts Z along the acoustic axis and X up, to match profilers that report in north-east-down, while the SDF sensor and ROS put x along it, so each sonar's messages are stamped in an `_acoustic` frame of the part's, rotated from the sensor's by that fixed rotation (x′ = z, y′ = −y, z′ = x). For a down-looking profiler that frame is north-east-down itself, X forward, Y starboard, Z down, which is the frame in which `SonarDetections` counts its across-track angles positive to starboard. A sounding at `rx_angles` θ then lies along (0, sin θ, cos θ), the same direction as an image beam at azimuth −θ, so one consumer can treat both alike; the profiler's point cloud is drawn in the same frame.
