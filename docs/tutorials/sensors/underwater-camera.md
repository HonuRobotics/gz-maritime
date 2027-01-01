# See through the water

See what water does to a camera's image, and change the water while the simulation runs. It starts from a [built workspace](../setup.md). At the end you have seen one scene in different waters, beside the same scene as in air.

Under water, a camera sees the water as much as what is in it: far objects
fade into a veil of the water's color, red goes first, and everything gets
darker the deeper you go.

```{figure} ../images/see-through-the-water.jpg
:alt: Four views of the same row of color charts. In air, all are plain. In type 3C water, only the nearest three show through a green veil. In type IB water, all show through a blue veil, the farthest faint. In type IB water at 3 m visibility, only the nearest three show through a green veil.

The scene of this tutorial in air (top left), in the demo's coastal water (top right), in clear ocean water (bottom left), and in that water with the visibility set to 3 m (bottom right).
```

## Run the demo

The demo world `kai_gazebo/worlds/underwater_camera_demo.sdf` has color
charts at 0.5 to 16 m in front of a camera, to see each water type:

```bash
gz sim -r underwater_camera_demo.sdf
```

The water is coastal, type `3C` in the Jerlov classification, which oceanographers use to sort natural waters by how clear they are. The [reference](../../reference/plugins/water-optics.md#water-optics-parameters) lists the types, and [Underwater optics and cameras](../../explanation/optics.md#seeing-through-the-water) explains how the camera uses them.

The GUI shows the plain image in its "Camera in air" panel and
what the camera sees through the water in "Camera under water": the camera publishes
`demo/camera/underwater/image` beside the plain `demo/camera/image`.

```{figure} ../../design/images/uw-expected-chart.png
What the chart must look like from 3 m deep, by range, in three waters.
```

The charts fan out from the nearest, 0.5 m away on the right, to the farthest, 16 m away on the left. In air, all six look alike. Through this water:

- The charts at 0.5 and 1 m stand out, but their colors are nearly gone: the red patch at the right edge looks as gray-green as the gray one.
- The chart at 2 m is a faint outline.
- The charts at 4, 8 and 16 m are lost in the green veil.

## Check what the world has

```bash
gz topic -e -t /world/default/water_optics_info -n 1
```

prints the water type, the visibility, and per channel the numbers a camera
uses. The [reference](../../reference/plugins/water-optics.md#water-optics-parameters) explains the main settings and links to the full list.

At the start, `jerlov` is `3C`, `visibility` is about 3.9 m, and `attenuation`, how fast the light of red, green and blue fades per meter, is about `1.16 1.23 1.65`.

## Change the water type

```bash
gz topic -t /world/default/water_optics/set -m gz.msgs.Param \
  -p 'params {key: "jerlov" value {type: STRING string_value: "IB"}}'
```

The types are listed in the [reference](../../reference/plugins/water-optics.md#water-optics-parameters).

`IB` is clear open ocean, and the veil turns from green to blue. All six charts are back, the one at 16 m faint. The green and blue patches of the near charts have their color again, but the red patch at 0.5 m is a dark gray: even clear water takes red first.

Check again: `visibility` is now about 46 m, and `attenuation` about `0.34 0.10 0.09`. Red fades more than three times as fast as green and blue.

## Change the visibility

```bash
gz topic -t /world/default/water_optics/set -m gz.msgs.Param \
  -p 'params {key: "visibility" value {type: DOUBLE double_value: 3}}'
```

Most elements of the plugin are keys. The [reference](../../reference/plugins/water-optics.md#changing-the-water-while-the-simulation-runs) says how to send each kind.

The water closes in: the charts at 4 m and beyond are gone, the one at 2 m is barely there, and the veil is green again. The camera in air shows no change.

Check again: `visibility` is 3 and `attenuation` about `1.61 1.60 1.98`, while `jerlov` is still `IB`. The visibility scales the type you chose, and clear ocean water made this murky looks much like the coastal water at the start.

Next:

- [Change the underwater visibility](../../how-to/sensors/underwater-visibility.md) in your own simulation, also from ROS 2.
- [Add an underwater camera](../../how-to/sensors/underwater-camera.md), to give your own world its water and your own vehicle a camera.
