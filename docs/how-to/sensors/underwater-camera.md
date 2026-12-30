# Add an underwater camera

Give the world its water, then give a vehicle an underwater camera. To see
the effect first, run the demo in
[See through the water](../../tutorials/sensors/underwater-camera.md).

## Give a world its water

The `kai_gazebo` worlds already have the water optics system: in a copy of one, change its `<jerlov>`.
In a world without it, add the system and name the kind of water, by its Jerlov type:

```xml
<plugin filename="gz-maritime-water-optics-system"
        name="gz::sim::maritime::WaterOptics">
  <jerlov>3C</jerlov>
</plugin>
```

Coastal water is greener and murkier than ocean water. Without the system, the world has clear water. The [reference](../../reference/plugins/water-optics.md#water-optics-parameters) explains the main settings and lists the water types.

| If your water is | Try | Visibility |
|---|---|---|
| Tropical open ocean, very clear | `IB` | about 46 m |
| A clear coast | `1C` | about 10 m |
| A typical harbor or coast | `3C` | about 4 m |
| A murky harbor, a river mouth | `7C` | about 1.7 m |

```{figure} ../../design/images/uw-jerlov-presets.svg
Every type: how fast each color fades, the color of the veil, and how far
you can see.
```

## Set how far you can see

Divers and pilots describe water by its visibility. Give it in meters and
the system scales the water type to it. Clearer water turns bluer, as
real water does, and none is clearer than pure water, about 100 m:

```xml
<plugin filename="gz-maritime-water-optics-system"
        name="gz::sim::maritime::WaterOptics">
  <jerlov>3C</jerlov>
  <visibility>8</visibility>
</plugin>
```

This is coastal, green water, but clearer than usual: a black target
disappears at about 8 m.

The water also changes while the world runs, on a
[topic](../../reference/plugins/water-optics.md#changing-the-water-while-the-simulation-runs).

## Add the camera

Use an `rgbd_camera` sensor, which renders color and depth together, give
it a `<topic>`, and put the underwater camera plugin inside it:

```xml
<sensor name="camera" type="rgbd_camera">
  <topic>rov/camera</topic>
  <update_rate>15</update_rate>
  <camera>
    <horizontal_fov>1.2</horizontal_fov>
    <image><width>640</width><height>480</height></image>
    <clip><near>0.1</near><far>60</far></clip>
    <depth_camera><clip><near>0.1</near><far>60</far></clip></depth_camera>
  </camera>
  <plugin filename="gz-maritime-underwater-camera-system"
          name="gz::sim::maritime::UnderwaterCamera">
    <exposure>auto</exposure>
  </plugin>
</sensor>
```

The far clip is where the camera stops seeing anything but water: past it,
every pixel is the veil. Keep it beyond the water's visibility.

The [reference](../../reference/plugins/underwater-camera.md#underwater-camera-parameters) explains the main settings and links to the full list.

## Bridge and view its image

The camera publishes `rov/camera/underwater/image` beside the plain
`rov/camera/image`. In the GUI, add an Image Display and pick the topic; in
ROS, bridge it like any camera:

```yaml
- gz_topic_name: rov/camera/underwater/image
  ros_topic_name: rov/camera/underwater/image
  ros_type_name: sensor_msgs/msg/Image
  gz_type_name: gz.msgs.Image
  direction: GZ_TO_ROS
- gz_topic_name: rov/camera/underwater/camera_info
  ros_topic_name: rov/camera/underwater/camera_info
  ros_type_name: sensor_msgs/msg/CameraInfo
  gz_type_name: gz.msgs.CameraInfo
  direction: GZ_TO_ROS
```

## The GUI view, and every camera at once

To see through the water in the GUI too, and in every camera without a
plugin on each, include the `underwater_optics` model:

```xml
<include>
  <uri>model://underwater_optics</uri>
</include>
```

The renderer then draws the water into every surface, on the GPU. An
underwater camera plugin in the same world passes its image through, so the
water is not applied twice. The water surface seen from below fades into
the water too, and open water with nothing in view is the water's color.

## Lights at depth

At night, or deep, there is no daylight: set the world's water to
`<daylight>0</daylight>` and give the vehicle spot lights. With the
`underwater_optics` model in the world, a spot or point light with `lamp` in
its name is a lamp, up to four: its light fades through the water both ways,
and the water scatters its beam back to the camera. Other lights, a harbor
light on a pier for one, are lit as in air:

```xml
<light type="spot" name="lamp_port">
  <pose>0.3 0.2 0 0 0 0</pose>
  <direction>1 0.1 -0.1</direction>
  <intensity>40</intensity>
  <attenuation><range>40</range><quadratic>0.02</quadratic></attenuation>
  <spot><inner_angle>0.5</inner_angle><outer_angle>1.0</outer_angle><falloff>1</falloff></spot>
  <cast_shadows>false</cast_shadows>
</light>
```

Turn a lamp off or move it while running with the world's `light_config`
service, like any light. Lamps cast no shadows here. A lamp set to an
intensity of 0 costs nothing.

## Add more water effects

- **Forward scatter** blurs what is far: `<forward_scatter>0.01</forward_scatter>`
  in the camera plugin, in a world without the `underwater_optics` model.
- **The camera's port**: `<port>flat</port>` refracts like a flat port
  (a narrower, magnified view), also without that model.
- **Caustics** dance on a shallow seabed under waves:
  `<caustics>1</caustics>` in the water optics, with the `underwater_optics`
  model in the world.
- **Light shafts** through the water under waves:
  `<light_shafts>1</light_shafts>` in the water optics, with the
  `underwater_optics` model in the world. They follow the sun and the same
  pattern as the caustics, and show best looking up or toward the sun.
- **Marine snow**: `<marine_snow>0.2</marine_snow>` in the water optics;
  specks show in the lamps' light.
- **Silt**: thrusters near the seabed stir up clouds that blind the
  camera and then settle. Add the silt system to the world, and to a
  vehicle the plugin that says where its thrusters are and how deep the
  seabed is:

  ```xml
  <!-- In the world -->
  <plugin filename="gz-maritime-silt-system" name="gz::sim::maritime::Silt"/>
  <!-- In the vehicle's model -->
  <plugin filename="gz-maritime-silt-system" name="gz::sim::maritime::SiltWash">
    <seabed_z>-6</seabed_z>
    <nozzle><link>thruster5</link><joint>thruster5_joint</joint></nozzle>
  </plugin>
  ```

  Or stir some up by hand, on `/world/default/silt/emit`; see the
  [reference](../../reference/plugins/water-optics.md#silt).
- **Bubbles**: include `model://bubble_stream` where a vent is, or copy
  its particle emitter onto a vehicle's link. Particles are drawn through
  the water like everything else.

The range and the default of each are in the source, in [`WaterOptics.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_water_optics/src/systems/WaterOptics.hh) and [`UnderwaterCamera.hh`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/gz_underwater_camera/src/systems/UnderwaterCamera.hh).
