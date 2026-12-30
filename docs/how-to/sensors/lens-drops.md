# Put rain on a camera's lens

A camera on a small boat rides close to the water, and in rain or spray
its lens is rarely clear. The `gz_lens_drops` package puts drops of water
on a camera sensor's images.

How the drops look, move and dry is in [Water on the lens](../../explanation/optics.md#water-on-the-lens).

It works with a plain `camera` sensor and the ogre2 render engine. A GPU is recommended, as for every camera ([Set up the workspace](../../tutorials/setup.md)). Only the sensor's images show the drops; the Gazebo GUI's view stays clear.

## Add it to a camera

Put the plugin inside the camera's `<sensor>`, next to `<camera>`. With the
camera of [Add sensors](../own-vehicle/sensors.md):

```xml
<sensor name="camera" type="camera">
  <frame_id>${name}/camera_link</frame_id>
  <topic>${name}/camera/image</topic>
  <update_rate>15</update_rate>
  <always_on>true</always_on>
  <camera>
    <horizontal_fov>1.2</horizontal_fov>
    <image><width>640</width><height>480</height></image>
    <clip><near>0.05</near><far>200</far></clip>
  </camera>
  <plugin filename="gz-maritime-lens-drops-system"
          name="gz::sim::maritime::LensDrops">
    <rain_rate>10</rain_rate>
    <focus>0.5</focus>
  </plugin>
</sensor>
```

The [reference](../../reference/plugins/lens-drops.md#lens-drops-parameters) explains the main settings and links to the full list.

The plugin is installed with the workspace, and the workspace's setup
script tells Gazebo where to find it.

## Change the rain while it runs

Each camera with the plugin takes changes on its own topic, named after the
sensor:

```bash
gz topic -t /world/default/model/my_boat/link/camera_sensor/sensor/camera/lens_drops/set \
  -m gz.msgs.Param \
  -p 'params { key: "rain_rate" value { type: DOUBLE double_value: 40 } }'
```

From ROS, bridge the topic to `ros_gz_interfaces/msg/ParamVec`. The reference covers what else [the topic takes](../../reference/plugins/lens-drops.md#changing-the-drops-while-the-simulation-runs) and what the plugin [reports](../../reference/plugins/lens-drops.md#state).

## Ground truth for perception

With `<mask>true</mask>`, the plugin also publishes `.../lens_drops/mask`.
Its format is in the [reference](../../reference/plugins/lens-drops.md#mask). Use it to train or score a raindrop detector against the camera's images.

## Things to know

- **Simulation time.** The drops are stepped on simulation time: a paused
  world keeps its drops, and a reset wipes the lens.
- **Order.** The drops are on the glass, so the image goes through them
  first; then come the lens's [glare](glare.md), if the camera has it, and
  the camera's own `<distortion>` and `<noise>`, whichever plugin is first
  in the file.
- **Cameras.** Only `type="camera"`: an RGBD, depth, wide-angle or
  thermal camera is refused with an error.
- **Cost.** The drops are drawn only for frames the camera renders, and
  only when they changed; a dry lens costs nothing.
