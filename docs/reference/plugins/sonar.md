# Sonar

What a sonar sensor, the sonar world system and the acoustic marks read, and what the sonars publish. How the model works is in [Sonar](../../explanation/sonar.md).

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

Parameters shared by the three types. The defaults come from each type's exemplar where its documentation gives a value; "chosen" marks a value the exemplar does not document, set to something plausible.

| Parameter | Meaning | Imaging (ECHO) | Profiling (Surveyor 240-16) | Sidescan (Omniscan 450 SS) | Typical range |
|---|---|---|---|---|---|
| `<update_rate>` (sensor) | Pings per second; the engine also caps it at c/2R so one ping's echoes return before the next | 10 Hz (up to 25) | 10 Hz (up to 20) | 10 Hz (up to 20) | 1 to 25 Hz |
| `frequency` | Center frequency in Hz; sets absorption | 700 000 | 240 000 | 450 000 | 200 kHz to 2.25 MHz |
| `horizontal_fov` | Width of the fan about the sensor's z axis, rad | 2.094 (120°) | 1.396 (80°) | 0.0087 (0.5°) | 0.5° to 140° |
| `vertical_fov` | Thickness of the fan about the sensor's y axis, rad | 0.349 (20°) | 0.070 (4°) | 0.873 (50°) | 1° to 50° |
| `beams` | Beams across the fan | 256 | 160 (the fan's intensity before detection; the soundings per ping are `max_soundings`) | 1 | 1 to about 1000; at most 2048 |
| `beam_width` | Two-way −3 dB width of one beam across the fan, rad | 0.026 (1.5°) | 0.017 (1°, its angle-of-arrival resolution; 7° for `detection` `beamformed`) | the horizontal FOV | 0.25° to 3° |
| `sidelobe_level` | First sidelobe relative to the main lobe, dB | −25 (chosen, typical of a shaded array) | −13 (chosen) | −13 (chosen) | −13 (unshaded array) to −40 (heavily shaded) |
| `range/min`, `range/max` (or `range_min`, `range_max`) | Range window, m | 0.2, 30 | 2.5, 50 | 1 (chosen), 50 | min 0.1 to 5; max 5 to 300; 0 ≤ min < max |
| `samples` | Range samples per beam per ping | 1024 (chosen) | 400 | 600 | 200 to 4000; at most 20 000 |
| `pulse_length` | Transmit pulse, s; sets range resolution cτ/2 | 1e-5 (7.5 mm) | 1e-4 (chosen) | 1e-4 (chosen) | 10 to 200 µs |
| `sound_speed` | Speed the device assumes when it converts time to range, m/s. The world's `<sound_speed>` is the truth; a difference between them biases every range, as a mis-set sonar does | the world's value | the world's value, reported in the message only, since soundings are travel times | the world's value | 1400 to 1550 |
| `gain` | Receiver gain applied before the levels are published: a fixed value in dB, or `auto`, which puts each frame's median echo 24 dB below full scale but never clips more than its brightest 0.1 % of echoes | 52 (chosen) | 45 (chosen) | 45 (chosen) | auto, or 0 to 60 dB |
| `gain_time_constant` | With `auto`, how quickly the gain follows the scene, s; 0 sets it from each ping alone | 0 | 0 | 1 | 0 to 5 |
| `tvg` | Time-varied gain: `none`, `spreading` or `spreading_absorption` | spreading_absorption | none | spreading_absorption | one of the three |
| `tvg_spreading` | The spreading term of the time-varied gain, dB per decade of range: `tvg_spreading`·log₁₀R | 30 | 30 | 30 | 20 to 40 |
| `noise_floor` | Noise at the receiver, added before the time-varied gain and the gain, dB re the echo of a 1 m² target 1 m away on axis; higher is harder and shortens the useful range | −140 (chosen) | −150 (chosen) | −150 (chosen) | −160 (quiet) to −110 (noisy) |
| `speckle` | Multiply each sample by the speckle factor | true | true | true | true or false |
| `labels` | Publish the ground-truth labels topic, `<topic>/labels` | false | false | false | true or false |
| `always_ping` | Ping with no subscriber too | false | false | false | true or false |

Output parameters that only one type uses:

| Type | Parameter | Meaning | Default | Typical range |
|---|---|---|---|---|
| Imaging | `dynamic_range` | The levels below full scale that the published 8-bit image spans, dB | 60 | 40 to 80 |
| Profiling | `detection` | How angles are found: `beamformed` (one sounding per beam) or `angle_of_arrival` (the strongest echoes, any angle) | angle_of_arrival | either |
| Profiling | `max_soundings` | Angle-of-arrival detection: the fan's sectors, so the most soundings per ping | 20 | 10 to 40; at most 1024 |
| Profiling | `detection_threshold` | Echo level above the noise at its range that counts as a sounding, dB; at 10, noise alone passes a few of the Surveyor's 64 000 samples a ping, at 15 practically none | 15 (chosen) | 12 to 20 |
| Profiling | `range_noise` | Standard deviation of range at high signal-to-noise ratio, m; grows as the ratio falls | half a range step (chosen; the Surveyor's precision is not published) | 0.005 to 0.1 |
| Profiling | `angle_noise` | Standard deviation of a sounding's angle, rad | 0.009 (0.5°, chosen) | 0.1° to 2° |
| Profiling | `water_column` | Also publish the thin-fan intensity before detection | false | true or false |

### Parameters that tune the image

| Parameter | Effect | Easier | Harder |
|---|---|---|---|
| `noise_floor` | Noise at the receiver, dB; it rises with range in the image, as the time-varied gain does | −150 | −110 |
| `gain` | A fixed gain in dB (52 by default), or `auto`, which scales each frame by its own echoes and so erases their absolute level | the default | a fixed gain too low or too high, or `auto` for a classifier |
| `speckle` | The grain of a real sonar image | `false` | `true` |
| `range_max` | The range window, m | close to the targets | much longer |

### Advanced parameters

These set how finely the engine samples the scene, not anything about the sonar, and the defaults are chosen for accuracy. Lowering them is the way to buy speed, at the cost of fidelity; see [Sonar performance](../../explanation/sonar-performance.md).

| Parameter | Meaning | Imaging (ECHO) | Profiling (Surveyor 240-16) | Sidescan (Omniscan 450 SS) | Trade-off |
|---|---|---|---|---|---|
| `rays_per_beam` | Rays across one beam width; a whole number, at most 32 | 4 | 4 | 8 | The largest lever: the cameras' width and the work per ping scale with it. Below 4, small targets and edges fall between rays and shadows lose detail; 2 is the practical minimum |
| `elevation_rays` | Rays across the vertical field of view, counted at a span of 2; a whole number, at most 2048 | 64 | 16 | 400 | Fewer rays leave gaps in range on surfaces seen at grazing angles, which the footprints from neighboring rays only partly fill |
| `threads` | Most threads one ping of this sonar runs on, its own worker included; a whole number from 1 to 1024. Unset, a ping uses the whole shared pool and takes its turn at it | unset | unset | unset | A ping waits its turn behind any other sonar's ping, which for a sidescan or profiler beside an imaging sonar is far longer than its own work; 1 keeps the ping on the sonar's own worker and never waits, which suits those small fans, and is slow for an imaging sonar |
| `elevation_span` | How far the rays reach out of the fan, in half-widths of the vertical beam; the ray count scales with it. From 0.1 to 10, with `vertical_fov` times `elevation_span` under 170° | 3 | 2 | 2 | Wider shows more of the faint seabed below the beam; 3 costs about 50 % more rays than 2 |

### Limits and errors

The reader is strict. Every value except `water_column` is checked when the sensor loads, and a sensor with a bad one is refused with an error that names it, while the rest of the world runs: a value that is not a finite number (or `true` or `false` for a flag), a count that is not a whole number from 1 to its limit above, a range window without 0 ≤ min < max, or a number outside its range. Angles are in radians: `horizontal_fov` from 0.0001 to 2π, `vertical_fov` and `beam_width` from 0.0001 to π, `angle_noise` up to π/2, so a field of view given in degrees is refused rather than read as nineteen turns. `elevation_span` is from 0.1 to 10, and `vertical_fov` times `elevation_span` stays under 170°. `frequency` is from 1 kHz to 10 MHz, `range/max` from 0.1 m to 10 km, `pulse_length` from 0.1 µs to 0.1 s, `sound_speed` from 1300 to 1700 m/s, and levels within 300 dB of zero. The values together are then sized up before anything is built: the fan (horizontal field of view plus four beam widths) may not pass a full circle, and may have at most 32 768 azimuth columns of rays, 2 million rays and 33 million column samples (columns times `samples`); the cameras that draw it may be at most six, 8192 pixels a side and 67 million pixels in all. The error says which limit and which parameters to reduce. An element it does not know is ignored with a warning, since it is most likely a misspelling.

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

The values are illustrative, not calibrated. The shipped worlds use −27 dB for their sandy seabeds, Mackenzie's figure, which is darker than the APL-UW handbook's sand (below).

The full set of acoustic properties, with a sense of scale for each. The figures are order-of-magnitude guides for choosing values, to be checked against the cited sources before anything is calibrated.

On a visual or a model:

- `gz:acoustic_lambert`: diffuse backscatter strength, 10 log₁₀ μ, in dB. Lambert-equivalent values for the generic bottom types of [APL-UW TR 9407](https://apps.dtic.mil/sti/pdfs/ADB199453.pdf) (1994; approved for public release in 1997) (Table 3, pp. IV-23 to IV-25, and Figure 2, p. IV-26), read at 30 kHz and 20° grazing: about +1 dB for rough rock, −6 for rock, −10 for cobble, −13 for sandy gravel, −18 to −19 for sand and −23 to −28 for silt. The handbook covers 10 to 100 kHz, below these sonars' 240 to 700 kHz, where its values run a few dB stronger, so applying them here is an extrapolation. The built-in default for objects is −20 dB.
- `gz:acoustic_specular`: strength of the glint near normal incidence, 10 log₁₀ R², in dB, with R the reflection coefficient at normal incidence, which the impedance contrast between water and the surface sets (APL-UW TR 9407, Eq. 37, p. IV-27). From about −20 dB, a faint glint off a rough surface, to around 0 dB for smooth, hard surfaces such as glass, metal plate or concrete; at 0 dB a sphere has the target strength of a rigid one, so the 0.2 m glass float at −3 dB is about −23 dB. Off unless set.
- `gz:acoustic_specular_width`: angular width of that glint, in radians ([Jackson and Richardson, High-Frequency Seafloor Acoustics](https://link.springer.com/chapter/10.1007/978-0-387-36945-7_6)). From 0.02 to 0.03 (1 to 2°) for very smooth surfaces to 0.17 to 0.35 (10 to 20°) for rough ones; about 0.07 (4°) suits most man-made objects.
- `gz:acoustic_transparent`: the sonar does not see this surface. `true` or `false`.

A value that is not a finite number (or not `true` or `false`, for `gz:acoustic_transparent`) is logged as an error and ignored.

In the world's sonar system:

- `<seabed>`: the seabed models and their Lambert and specular values, on the same scale as above.
- `<default>`: values for any surface not otherwise set. Same scale as `gz:acoustic_lambert`; −20 dB if the world sets nothing.
- `<temperature>`, `<salinity>`: water properties that set absorption at each sonar's frequency ([Francois and Garrison 1982](https://data-ww3.ifremer.fr/BIB/Francois_Garrison_JASA1982.pdf); [MB-System mbabsorption](https://www.ldeo.columbia.edu/res/pi/MB-System/mbweb/html/mbabsorption.html)). Temperature from 0 to 30 °C, with Singapore harbor water around 29 to 30 °C; salinity from 0 PSU (fresh) to 35 PSU (open ocean), with harbors and estuaries often 20 to 32 PSU. The resulting absorption, at 10 °C and 35 PSU, is roughly 0.03 dB/m at 100 kHz, 0.1 dB/m at 450 kHz and 0.3 dB/m at 900 kHz, rising steeply above 1 MHz.
- `<seed>`: where every sonar's random draws start, mixed with each sensor's name and the ping number, so two sonars in one world draw differently and a run repeats. An integer; 0 by default, which is a seed like any other.
- `<sound_speed>`: one value for the whole water column, which sets range from travel time ([speed of sound in seawater](https://en.wikipedia.org/wiki/Speed_of_sound#Seawater)). From about 1400 m/s (cold fresh water) to 1550 m/s (warm salt water); 1500 m/s is the nominal value, and warm tropical harbor water is around 1540 m/s. It is set on its own, not derived from the temperature and salinity, which set only absorption; a world that wants the two to agree sets the value they give.

## Messages

| Sonar | ROS 2 message | Notes |
|---|---|---|
| Imaging | `marine_acoustic_msgs/ProjectedSonarImage` | Beam directions, the range of each sample, frequency, sound speed and beam widths, and the uint8 beam × sample data, in one message |
| Profiling | `marine_acoustic_msgs/SonarDetections` | Per sounding: two-way travel time, across-track angle (`rx_angles`), along-track angle (`tx_angles`), intensity and a flag (OK, or rejected by the sonar or by a filter). The arrays can change length from ping to ping, so a variable number of soundings fits. This mirrors the Surveyor's own angle and time-of-flight packet, and leaves the conversion from travel time to range to the team, as on the real sensor |
| Profiling water column (optional) | On `<topic>/water_column`, gz-transport only for now | The thin-fan intensity before bottom detection, as levels in dB, when the sensor sets `<water_column>true</water_column>` |
| Sidescan | `marine_acoustic_msgs/ProjectedSonarImage`, one beam per message | Each side is its own sensor, as each side of the Omniscan's bar is a transducer of its own, and each ping is one beam: its direction, the range of each sample, and the samples as float32 in dB, with time-varied gain for spreading and absorption applied by default, which the gz-transport message carries so it can be removed (see [Sidescan](../../explanation/sonar.md#sidescan)). `marine_acoustic_msgs` has no sidescan message; using the imaging sonar's message means one consumer path, one conversion and one visualization for both. Nothing in the message marks the values as dB, so that is a documented convention |
| Ground truth (optional) | Per-sample label ids and the name of each, on `<topic>/labels` (gz-transport only for now). One id per model and set of acoustic properties, up to 254 at once; a removed model's ids are reused, lowest first, so read the names with each ping | Never on the sensor topic; an imaging sonar cannot resolve elevation, so 3D points from it would be information the real sensor never gives |

The imaging sonar always publishes an 8-bit beam-by-sample image, as the ECHO delivers it.

Inside Gazebo the sensors publish gz-transport messages of gz-maritime's own, `gz.maritime.sonar.SonarImage`, `SonarDetections` and `SonarLabels`, generated with gz-msgs. `ros_gz_bridge` converts only the DVL message from `marine_acoustic_msgs`, so `kai_sonar_bridge` converts these to `ProjectedSonarImage` and `SonarDetections`.

### The ROS 2 bridge

No sensor publishes a point cloud. RViz has no display for the `marine_acoustic_msgs` types, so `kai_sonar_bridge` also publishes, optionally and for viewing only: the imaging sonar's data drawn as a fan and each sidescan's lines stacked into a scrolling waterfall, both as `sensor_msgs/Image` on `<topic>/view`; and the profiler's soundings as a `sensor_msgs/PointCloud2` on `<topic>/points`, in the soundings' frame, which TF places with the vehicle's pose. These are display aids built from the sensor messages, not sensor outputs. The bridge is lazy, as `ros_gz_bridge` is with `lazy`: it subscribes to a sonar's gz topic only while one of that sonar's ROS topics (the data, the view or the points) has a subscriber, and leaves it when the last one goes, so a running bridge with nobody listening in ROS is not a subscriber and the sonar does not ping for it. It checks its publishers' subscriber counts on a timer, every `subscription_heartbeat` (200 ms by default), which is how long the first ping can wait and the sonar can run on; the count is read directly, so the check does not depend on the middleware delivering matched events. `lazy:=false` subscribes from the start. While subscribed, it converts a ping only when one of its topics has a subscriber, and draws a view only when the view has one. The bridge publishes everything with a reliable QoS by default, keeping the last five messages: a reliable publisher serves both reliable subscribers, as RViz's displays are by default, and best-effort ones, as the sensor-data QoS is, where a best-effort publisher would leave a reliable subscriber with nothing. The `reliability` parameter (`reliable` or `best_effort`) and `depth` change that for the whole bridge, for a lossy link where resending a 270 kB image costs more than losing it; that case is not measured. Topics follow the vehicle's part rule, `/<vehicle>/<part name>/image` (for example `/bluerov2/sonar_forward/image`), which keeps one name per instance; the sidescan's two sides add a level, `/<vehicle>/<part>/port/image` and `/stbd/image`, and the profiler publishes `/<vehicle>/<part>/detections`.

### Frames

Images and soundings follow one frame convention. `ProjectedSonarImage` puts Z along the acoustic axis and X up, to match profilers that report in north-east-down, while the SDF sensor and ROS put x along it, so each sonar's messages are stamped in an `_acoustic` frame of the part's, rotated from the sensor's by that fixed rotation (x′ = z, y′ = −y, z′ = x). For a down-looking profiler that frame is north-east-down itself, X forward, Y starboard, Z down, which is the frame in which `SonarDetections` counts its across-track angles positive to starboard. A sounding at `rx_angles` θ then lies along (0, sin θ, cos θ), the same direction as an image beam at azimuth −θ, so one consumer can treat both alike; the profiler's point cloud is drawn in the same frame.
