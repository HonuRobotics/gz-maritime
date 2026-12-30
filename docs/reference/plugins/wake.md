# Wake

## Wake markup

A vehicle that leaves a wake on the water carries the wake system,
`gz-maritime-wake-system`, in its model, with its hulls at the waterline.

```xml
<plugin filename="gz-maritime-wake-system"
        name="gz::sim::maritime::Wake">
  <hull>
    <pose>0 0.25 0.02 0 0 0</pose>
    <length>1.2</length>
    <beam>0.15</beam>
    <draft>0.08</draft>
  </hull>
</plugin>
```

- `<hull>` is an ellipse at the waterline, up to four; a catamaran has two.
- `<pose>` sets its centre at the waterline in the model's frame, its length along x. Only x, y, z and the yaw count.
- `<length>` and `<beam>` set its axes, in metres.
- `<draft>` sets how deep it sits, in metres.

Every element, with units and defaults, is documented in the source, in [`Wake.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_wake/src/systems/Wake.hh).

A hull with a size that is missing or not positive is an error that names
it, and it is left out; so are hulls past the fourth. With no hull left the
vehicle leaves no wake. How the wakes are computed is in the
[gz_wake README](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_wake/README.md).
