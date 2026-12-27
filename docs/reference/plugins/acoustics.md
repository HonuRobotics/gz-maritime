# Acoustics

The settings of an acoustic pinger, what a receiver publishes, and when it hears a ping. The full list of tags, for the pinger, the receiver and the world system, is in the [gz_acoustics README](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_acoustics/README.md).

## Pinger settings

```xml
<plugin filename="gz-maritime-acoustic-pinger-system"
        name="gz::sim::maritime::AcousticPinger">
  <name>my_pinger</name>           <!-- default: the model's name -->
  <link_name>link</link_name>      <!-- default: the canonical link -->
  <pose>0 0 -1.5 0 0 0</pose>      <!-- in the link frame -->
  <frequency>30000</frequency>     <!-- Hz -->
  <period>1</period>               <!-- s between pings -->
  <offset>0</offset>               <!-- s into the period -->
  <reach>300</reach>               <!-- m; 0 is no limit -->
  <active>true</active>
</plugin>
```

Pingers on one period with different offsets ping in turn, as the
RoboNation rules have it. A pinger above the water sends nothing.

## Readings

A receiver publishes one message per ping it hears, a `gz.msgs.Param` bridged to
`ros_gz_interfaces/msg/ParamVec`, with these parameters:

| Name | What |
|---|---|
| `bearing` | rad, counter clockwise from the sensor's x |
| `elevation` | rad, positive up; a pinger below gives a negative value |
| `frequency` | Hz of the ping |
| `amplitude` | dB relative to 1 m, -20 log10 of the distance, with the receiver's `<amplitude_noise>` |
| `valid` | false when another ping in band arrived while an earlier one still sounded |
| `range` | m, only with `<range>true</range>` |
| `emit_time` | s of simulation time the pinger sent it, only with `<emit_time>true</emit_time>` |

The stamp of a reading is when the ping arrived: when it was sent plus the
distance over the speed of sound.

## When a ping is heard

A receiver has no `<update_rate>`: it reports when a ping arrives. A ping is
heard when both ends are under the water, the receiver is within the
pinger's reach, the frequency is in the receiver's band, it comes from
inside the receiver's field of view (`<min_elevation>` to `<max_elevation>`,
every direction by default), and it isn't lost to the dropout near the
reach. The water is the flat `<water_level>`, not the waves.
