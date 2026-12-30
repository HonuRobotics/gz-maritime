# Sun glare in a camera's lens

Add the sun's glare to a camera sensor's images.

Looking into the sun is the hard case for a camera on the water: the sun
itself and its glare inside the lens. A renderer's camera has a perfect
lens. The glare plugin gives it a real one.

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

`<veil>`, `<bloom>` and `<flare>` set how much of each. The [reference](../../reference/plugins/glare.md) covers the other main settings and what the plugin reports, and links to the full list.

## Change it while the world runs

```bash
gz topic -t /world/default/model/my_boat/link/camera_sensor/sensor/camera/glare/set \
  -m gz.msgs.Param \
  -p 'params { key: "flare" value { type: DOUBLE double_value: 0.8 } }'
```

## Things to know

- **Nothing blocks the sun.** A building in front of the sun does not stop
  its glare: the pass does not know what is in front of what.
- **Order.** Glare comes before the camera's own noise and distortion, as
  in a real camera. With [drops on the lens](lens-drops.md) the image goes
  through the drops first, whichever plugin is first in the file.
- **Cost.** Nothing measurable, and nothing at all with the sun behind the
  camera and no bloom.
