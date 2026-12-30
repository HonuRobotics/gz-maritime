# Acoustic locator pingers

The settings of an acoustic pinger, what a receiver publishes, and when it hears a ping. Every parameter, with its unit and default, is documented in the source: the pinger's in [`LocatorPinger.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_locator_pinger/src/systems/LocatorPinger.hh), the receiver's in [`AcousticReceiver.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_locator_pinger/src/systems/AcousticReceiver.hh) and the world system's in [`LocatorPingerWorld.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_locator_pinger/src/systems/LocatorPingerWorld.hh).

The propagation model is a simple one, with straight rays and no echoes: see [What the model assumes](../../explanation/locator-pinger.md#what-the-model-assumes).

## Pinger settings

```xml
<plugin filename="gz-maritime-locator-pinger-system"
        name="gz::sim::maritime::LocatorPinger">
  <name>my_pinger</name>
  <pose>0 0 -1.5 0 0 0</pose>
  <frequency>30000</frequency>
  <period>1</period>
  <offset>0</offset>
  <max_range>300</max_range>
</plugin>
```

- `<name>` is the pinger's own in the world. Its settings change while the simulation runs on the topic `/world/<world>/locator_pinger/<name>/set`, a `gz.msgs.Param`.
- `<pose>` places it in the frame of the link that carries it.
- `<frequency>` (Hz) is what it sends. `<period>` and `<offset>` (s) set when.
- `<max_range>` (m) is the farthest a receiver hears it. The default, 0, is no limit.

Pingers on one period with different offsets ping in turn, as the
RoboNation rules have it. A pinger above the water sends nothing.

## Readings

A receiver publishes one message per ping it hears, a `gz.msgs.Param` bridged to
`ros_gz_interfaces/msg/ParamVec`. Its main parameters:

- `bearing` and `elevation` give the direction of the pinger in the sensor's frame, in radians. The bearing is counterclockwise from the sensor's x, and the elevation is positive up, so a pinger below gives a negative value.
- `valid` is false when the ping overlapped another in the receiver's band.
- `range` is there only when the receiver sets `<range>true</range>`.

The others are listed in [`AcousticReceiver.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_locator_pinger/src/systems/AcousticReceiver.hh).

The stamp of a reading is when the ping arrived: when it was sent plus the
distance over the speed of sound.

## When a ping is heard

A receiver has no `<update_rate>`: it reports when a ping arrives. A ping is
heard when both ends are under the water, the receiver is within the
pinger's max range, the frequency is in the receiver's band, it comes from
inside the receiver's field of view (`<min_elevation>` to `<max_elevation>`,
every direction by default), and it isn't lost to the dropout near the
max range. The water is the flat `<water_level>`, not the waves.
