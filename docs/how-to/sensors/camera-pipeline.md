# A real camera's image

A renderer's camera gives a clean image: every row from the same instant,
no grain, even to the corners, every pixel as drawn. A camera on a robot
does not, and a perception pipeline tuned on clean images meets the
difference on the first day at sea.

## Add the pipeline to a camera

```xml
<sensor name="camera" type="camera">
  <camera>...</camera>
  <plugin filename="gz-maritime-camera-effects-system"
          name="gz::sim::maritime::CameraPipeline">
    <noise>0.3</noise>
    <readout_time>0.02</readout_time>
    <compression>0.4</compression>
  </plugin>
</sensor>
```

Leave an element out and that part does nothing; with none, the image is
as rendered.

| For | Set |
|---|---|
| Grain, as in low light or at high gain | `<noise>`, 0 to 1 |
| A rolling shutter | `<readout_time>`, in seconds: 0.01 to 0.03 for most small cameras |
| A video link short of bit rate | `<compression>`, 0 to 1 |
| Dark corners | `<vignette>`, 0 to 1 |
| A colour cast | `<white_balance>`, gains on `r g b` |
| An image too dark or too bright | `<exposure>`, in stops |

## The rolling shutter

Most small cameras read their rows one after another. While the boat
turns, each row sees the world a little later: turning sideways, what
stands upright leans; pitching, the image stretches or squeezes up and
down; rolling, straight lines bend. The plugin takes how fast the camera
turns from its link, so there is nothing to wire: give it the
`<readout_time>` of your camera.

## Change it while the world runs

```bash
gz topic -t /world/default/model/my_boat/link/camera_link/sensor/camera/pipeline/set \
  -m gz.msgs.Param \
  -p 'params { key: "compression" value { type: DOUBLE double_value: 0.7 } }'
```

The white balance goes as `white_balance_r`, `white_balance_g` and
`white_balance_b`. `.../pipeline/state` reports the values and how fast
the camera turns.

## Things to know

- **Order.** The pipeline comes after everything else on the camera:
  [drops on the lens](lens-drops.md), [glare](glare.md), and the sensor's
  own `<noise>`, whichever plugin is first in the file.
- **Not a codec.** Compression is how a starved link looks, frame by
  frame: no bit rate, no delay.
- **Nothing automatic.** Exposure and white balance are what you set.
- **Exposure is a gain on the rendered image.** The image is already 8
  bits when the pipeline gets it: with `-2` a blown sky turns a flat grey
  and no highlight comes back, and with a large positive value the
  shadows show steps.
- **gz-sim's lens flare comes last.** It adds its pass after the pipeline
  has gone on the camera, so its flare is drawn clean over the noise.
- **Each camera its own grain.** The noise comes from the sensor's name
  and the `<seed>`: a stereo pair never shares it.
- **Cost.** Nothing measured with everything on, for a 1080p camera at
  30 Hz; nothing at all at the defaults, when the pass is off.
