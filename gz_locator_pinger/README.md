# gz_locator_pinger

Acoustic locator pingers for Gazebo Sim: sources that ping on a schedule at
a frequency, and receivers that report the direction each ping they hear
came from. The propagation model is a simple one: a straight ray from pinger to
receiver, in an infinite, anechoic field, with the delay at the speed of
sound, spherical spreading and a few rules that each can be switched off.
There is no ray bending, no sound speed profile, no reverberation and no
waveform. That suits the short ranges of the VRX scenarios and is enough to
exercise a vehicle's autonomy; it is not an acoustician's model. See
[What the model assumes](../docs/explanation/locator-pinger.md#what-the-model-assumes).

It continues VRX's `AcousticPingerPlugin`, which kept the pinger as a
position inside the receiving boat's plugin. Here a pinger is a thing in
the world, on a link, and a receiver is a sensor on a link.

Three plugins:

| Library | Kind | What |
|---|---|---|
| `gz-maritime-locator-pinger-system` | model | Puts a pinger on one of the model's links. |
| `gz-maritime-locator-pinger-world-system` | world | Makes the pingers ping and reads the receivers. |
| (the same library) | custom sensor | `<sensor type="custom" gz:type="acoustic_receiver">` on any link. |

The world names nobody: the locator pinger system finds pingers and receivers on
every model, a model spawned while the world runs included.

## A pinger

```xml
<model name="buoy_green">
  <static>true</static>
  <link name="link"/>
  <plugin filename="gz-maritime-locator-pinger-system"
          name="gz::sim::maritime::LocatorPinger">
    <name>pinger_green</name>
    <link_name>link</link_name>
    <pose>0 0 -1.5 0 0 0</pose>      <!-- in the link frame -->
    <frequency>30000</frequency>     <!-- Hz -->
    <period>1</period>               <!-- s between pings -->
    <offset>0</offset>               <!-- s into the period -->
    <max_range>300</max_range>               <!-- m, max range; 0 is no limit -->
    <pulse_length>0.004</pulse_length>  <!-- s; 0 turns overlap off -->
    <active>true</active>
  </plugin>
</model>
```

The parameters, their units, defaults and ranges, and the keys of the `set` topic, are documented in the source, in [`LocatorPinger.hh`](src/systems/LocatorPinger.hh).

One pinger per link: the pinger is a component on its link, so a buoy
with two frequencies carries each on a link of its own. Its `<name>` is its
own in the world, since it scopes the `set` topic: a pinger that takes the
name of another is refused, with an error.

The pinger moves with its link. It pings at its offset and then every
period, on simulation time, from where it is at that moment. A pinger above
the water sends nothing. Pingers on one period with different offsets ping
in turn, as the RoboNation rules have it.

Change its schedule, frequency or max range, or switch it on or off, while the
world runs on `/world/<world>/locator_pinger/<name>/set`, a `gz.msgs.Param`:

```bash
gz topic -t /world/default/locator_pinger/pinger_green/set -m gz.msgs.Param \
  -p 'params { key: "active" value { type: BOOLEAN bool_value: false } }'
```

## A receiver

```xml
<sensor name="acoustic_receiver" type="custom" gz:type="acoustic_receiver">
  <frame_id>my_boat/hydrophone_link</frame_id>
  <topic>my_boat/acoustic_receiver</topic>
  <gz:acoustic_receiver>
    <frequency>30000</frequency>    <!-- Hz, band centre; 0 hears all -->
    <bandwidth>1000</bandwidth>     <!-- Hz, full width -->
    <range>false</range>            <!-- report the slant range too -->
    <emit_time>false</emit_time>    <!-- report when the ping was sent too -->
    <min_elevation>-1.5708</min_elevation>  <!-- rad, field of view -->
    <max_elevation>1.5708</max_elevation>
    <bearing_noise><noise type="gaussian"><mean>0</mean><stddev>0.03</stddev></noise></bearing_noise>
    <elevation_noise><noise type="gaussian"><mean>0</mean><stddev>0.03</stddev></noise></elevation_noise>
    <range_noise><noise type="gaussian"><mean>0</mean><stddev>1</stddev></noise></range_noise>
    <amplitude_noise><noise type="gaussian"><mean>0</mean><stddev>1</stddev><bias_stddev>6</bias_stddev></noise></amplitude_noise>
    <outlier_probability>0.02</outlier_probability>  <!-- random bearing -->
    <dropout_start>0.8</dropout_start>  <!-- fraction of a pinger's max range -->
  </gz:acoustic_receiver>
</sensor>
```

It publishes one `gz.msgs.Param` per ping it hears on its `<topic>`, with
its `<frame_id>` in the header and the arrival time as the stamp: the time
the ping was sent plus the distance over the speed of sound, which falls
between two steps. Bridge it to `ros_gz_interfaces/msg/ParamVec`.

The elements of the block, the keys of a reading and the noise blocks are documented in the source, in [`AcousticReceiver.hh`](src/systems/AcousticReceiver.hh).

`bearing`, `elevation` and `range` are VRX's key names, so a VRX client
reads them unchanged. There is no `<update_rate>`: the rate is the pings'.
Retune it on `<topic>/set` with `frequency` and `bandwidth`.

A passive receiver hears a direction, not a distance, and four things would
give the distance away:

- **`range` and `emit_time`.** Both are off unless asked for. The stamp
  less `emit_time` is the distance over the speed of sound.
- **The amplitude.** It is the spreading loss, so without noise
  10^(-amplitude / 20) is the distance exactly. Noise around zero averages
  out: over 25 pings, 3 dB of it gives the amplitude to about 0.6 dB, which
  is the range to about 7 %. What hides the range is a bias, which stands
  for the source level the receiver does not know: give a receiver that
  must not know its range an `<amplitude_noise>` with a `<bias_stddev>`
  and some `<stddev>`. A receiver with `<range>` off and no spread, no
  `<bias_stddev>` and no dynamic bias on its amplitude says so in a warning
  when it loads; a fixed `<bias_mean>` does not count, since it can be read
  in the SDF. One with no `<gz:acoustic_receiver>` block at all loads
  quietly.
- **The stamp.** It is the exact arrival, and a pinger fires at
  `offset + k * period`. With a known schedule the stamp gives the range:
  in `test/worlds/pingers.sdf` the listener's stamps are whole seconds plus
  0.1 s, its 150 m at 1500 m/s. A real receiver in step with the pinger can
  do the same, so this one is left as it is.

## Who hears what

A ping reaches a receiver after the distance over the speed of sound, at
the receiver's position then. The receiver hears it when:

1. both ends are below `<water_level>` (`<underwater_only>`),
2. the distance is within the pinger's max range, its `<max_range>`,
3. the frequency is in the receiver's band,
4. it comes from inside the receiver's field of view, from
   `<min_elevation>` to `<max_elevation>` in the sensor's frame (by default
   every direction, straight up through its own hull included),
5. it is not lost to the receiver's dropout, whose chance rises in a
   straight line from `<dropout_start>` of the max range to certain at the
   max range.

The reading then gets the receiver's noise, per channel, and with
`<outlier_probability>` a bearing drawn at random. Two pings in the band
overlap when the later one arrives while the earlier one still sounds,
within the earlier one's pulse length, and both come out invalid. The check
is on the arrival times, not on the steps that notice them. A receiver's
readings wait one pulse length before they are published, for that check,
and are published in order of arrival.

## The world system

```xml
<plugin filename="gz-maritime-locator-pinger-world-system"
        name="gz::sim::maritime::LocatorPingerWorld">
  <speed_of_sound>1500</speed_of_sound>   <!-- m/s; 0 delivers at once -->
  <water_level>0</water_level>
  <underwater_only>true</underwater_only>
  <seed>0</seed>                          <!-- 0 draws a new one -->
  <publish_rate>1</publish_rate>          <!-- Hz, ground truth -->
</plugin>
```

It publishes every pinger's state on `/world/<world>/locator_pinger/pingers`, as
ground truth, and lists the receivers on `/world/<world>/locator_pinger/receivers`,
each a `gz.msgs.Param` with one child per entry. The second is how a GUI
finds the receivers, since its copy of a custom sensor loses its `gz:type`.
Both lists also go out while the world is paused, so a GUI opened before
play finds them.

The parameters, their defaults and the keys of both lists are documented in the source, in [`LocatorPingerWorld.hh`](src/systems/LocatorPingerWorld.hh).

A system added to a world that already runs starts with the pings of the
step before, not every ping since time zero.

Two seeds make a run repeat:

- **The noise** is gz-sensors', drawn from gz-math's generator as for every
  other sensor, so it repeats with `gz sim --seed`.
- **The dropouts and outliers** are this package's own rules. Each receiver
  draws them from a generator of its own, seeded from `<seed>` and its
  scoped name, so `<seed>` changes no other sensor. Those draws are written
  out (a Mersenne Twister, an FNV-1a hash of the name), so a seed repeats on
  every standard library.

## Compared with VRX

| | VRX `AcousticPingerPlugin` | gz_locator_pinger |
|---|---|---|
| Pinger | a point inside the boat's plugin | a plugin on any link, moves with it |
| Pingers | one per boat plugin | any number, ground truth for all |
| Output | sampled at `update_rate` | one reading per ping |
| Frequency, schedule | none | frequency, period, offset |
| Range | always | optional |
| Frame | model pose relative to parent | the sensor's world pose |
| Delay | none | distance / speed of sound |
| Max range, band, water, overlap | none | each a rule |
| Message | `Param`, header grows each publish | `Param`, one header entry |

Not yet: occlusion by hulls or terrain, time differences per hydrophone,
transponders (USBL), and drawing pingers in the GUI. The water is the flat
`<water_level>`, not the waves: a shallow hydrophone on a boat that follows
the waves is out of the water whenever it rises above that plane.

## Tests

```bash
colcon test --packages-select gz_locator_pinger && colcon test-result --verbose
```

`locator_pinger_core_test` checks the schedule, the geometry, the rules and the
serialization without a world; `locator_pinger_test` runs the systems in
`test/worlds`: one reading per ping from the right bearing and after the
right delay, band, max range, water and field of view, the set topics, the
ground truth, the lists on a paused world, a refused second pinger of one
name, a receiver and a pinger spawned at run time, a pinger and a receiver
removed, a pinger and a receiver moved (the bearing, the range and the
arrival from where each is), two pingers in turn and then on top of each
other, pings that overlap inside one step and across two, a seeded run
repeating (the noise with gz-math's seed, the dropouts and outliers with
`<seed>`), and a world reset dropping the pings still on their way.
