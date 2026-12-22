# Sun glare in a camera's lens

Looking into the sun is the hard case for a camera on the water: the sun
itself, its glare inside the lens, and its glint off every wave. A
renderer's camera has a perfect lens and a dull sea. Give it a real lens
and a sea that shines.

## Add the glare

Put the glare plugin inside the camera's sensor:

```xml
<sensor name="camera" type="camera">
  <camera>...</camera>
  <plugin filename="gz-maritime-camera-effects-system"
          name="gz::sim::maritime::CameraGlare"/>
</sensor>
```

With the world's sun in front of the camera you get:

- **a veil**: a haze over the whole image that washes out contrast, most
  around the sun;
- **bloom**: bright things bleed into what is next to them;
- **flare**: the sun's glow, a streak across it, and ghosts that cross the
  image as the camera turns.

`<veil>`, `<bloom>` and `<flare>`, each 0 to 1, set how much of each. The
sun is the world's first directional light that is on; name another with
`<sun>`. A sun under the horizon gives no glare.

## Glint on the water

The water surface draws the sun's glint with `<sunGlint>` among its shader
parameters, 0 (the default, none) to 10:

```xml
<plugin filename="gz-sim-water-visual-system"
        name="gz::sim::systems::WaterVisual">
  <shader>
    ...
    <parameters>
      ...
      <sunGlint>1</sunGlint>
    </parameters>
  </shader>
</plugin>
```

The sun is the same as the glare's and the underwater light shafts': the
world's first directional light that is on. A sun under the horizon gives
no glint. The site worlds' water models leave the parameter out, so they
have none: copy a water model into your world to turn it on. The glint is
far brighter than white, so with the glare plugin its bloom spreads it, as
on a real sensor.

## Change it while the world runs

```bash
gz topic -t /world/default/model/my_boat/link/camera_link/sensor/camera/glare/set \
  -m gz.msgs.Param \
  -p 'params { key: "flare" value { type: DOUBLE double_value: 0.8 } }'
```

`.../glare/state` reports where the sun is in the image (`sun_u`,
`sun_v`), its angle off the camera's axis, and whether the pass is on the
camera and drawing.

## Things to know

- **Nothing blocks the sun.** A building in front of the sun does not stop
  its glare: the pass does not know what is in front of what.
- **Order.** Glare comes before the camera's own noise and distortion, as
  in a real camera. With [drops on the lens](lens-drops.md) the image goes
  through the drops first, whichever plugin is first in the file.
- **Cost.** Nothing measurable, and nothing at all with the sun behind the
  camera and no bloom.
