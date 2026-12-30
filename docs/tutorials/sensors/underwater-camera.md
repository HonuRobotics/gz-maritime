# See through the water

See what water does to a camera's image, and change the water while the simulation runs. It starts from a [built workspace](../setup.md). At the end you have seen one scene in different waters, beside the same scene as in air.

Under water, a camera sees the water as much as what is in it: far objects
fade into a veil of the water's color, red goes first, and everything gets
darker the deeper you go.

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

## Change the water type

```bash
gz topic -t /world/default/water_optics/set -m gz.msgs.Param \
  -p 'params {key: "jerlov" value {type: STRING string_value: "IB"}}'
```

The types are listed in the [reference](../../reference/plugins/water-optics.md#water-optics-parameters).

## Change the visibility

```bash
gz topic -t /world/default/water_optics/set -m gz.msgs.Param \
  -p 'params {key: "visibility" value {type: DOUBLE double_value: 3}}'
```

Most elements of the plugin are keys. The [reference](../../reference/plugins/water-optics.md#changing-the-water-while-the-simulation-runs) says how to send each kind.

## Check what the world has

```bash
gz topic -e -t /world/default/water_optics_info -n 1
```

prints the water type, the visibility, and per channel the numbers a camera
uses. The [reference](../../reference/plugins/water-optics.md#water-optics-parameters) explains the main settings and links to the full list.

Next: [Add an underwater camera](../../how-to/sensors/underwater-camera.md), to give your own world its water and your own vehicle a camera.
