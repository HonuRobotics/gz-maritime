# Change the underwater visibility

Set how far cameras see under water in your own simulation, before a run or while it runs. To see the effect first, run the demo in [See through the water](../../tutorials/sensors/underwater-camera.md).

The visibility is the distance, in meters, at which a black target disappears. It belongs to the world, so every camera that sees the water sees the same one.

## Before a run: the world file

In a [copy of a world](../../tutorials/environment/index.md#before-a-run-the-world-file), give the water optics system a `<visibility>`. The `kai_gazebo` worlds have the system already, with a `<jerlov>` water type:

```xml
<plugin filename="gz-maritime-water-optics-system"
        name="gz::sim::maritime::WaterOptics">
  <jerlov>3C</jerlov>
  <visibility>8</visibility>
</plugin>
```

This is coastal water, clearer than usual: without the `<visibility>`, type `3C` gives about 4 m.

## During a run

From Gazebo, where `default` is the world's name:

```bash
gz topic -t /world/default/water_optics/set -m gz.msgs.Param \
  -p 'params {key: "visibility" value {type: DOUBLE double_value: 8}}'
```

From ROS 2, on the same topic, which `simulation.launch.xml` in `kai_bringup` bridges:

```bash
ros2 topic pub --once /world/default/water_optics/set ros_gz_interfaces/msg/ParamVec \
  "{params: [{name: visibility, value: {type: 3, double_value: 8.0}}]}"
```

With a launch file of your own, or a world with another name, bridge the two `water_optics` topics as in [`ros_gz_bridge.yaml`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/kai_bringup/config/ros_gz_bridge.yaml).

A reset of the world brings back the water of the world file.

## Read back what the world has

```bash
gz topic -e -t /world/default/water_optics_info -n 1
```

or, from ROS 2:

```bash
ros2 topic echo --once /world/default/water_optics_info
```

Look for `visibility`. If it did not change, the world refused the message, and a warning in the simulation's terminal says why. `simulation.launch.xml` shows warnings; `gz sim` on its own needs `-v 2`.

## Visibility and water type

The Jerlov type gives the water its color and a visibility of its own. A visibility you set scales the type, and the color moves with it: `3C` is green at 4 m and closer to turquoise at 8 m.

- **Changing the type keeps your visibility.** To go back to the type's own, send an empty string:

  ```bash
  gz topic -t /world/default/water_optics/set -m gz.msgs.Param \
    -p 'params {key: "visibility" value {type: STRING string_value: ""}}'
  ```

- **Type `I` takes no visibility**, since it stands for pure water. The aquatic center has this type, so send another one in the same message:

  ```bash
  gz topic -t /world/default/water_optics/set -m gz.msgs.Param \
    -p 'params {key: "jerlov" value {type: STRING string_value: "IB"}}
        params {key: "visibility" value {type: DOUBLE double_value: 8}}'
  ```

- **The range** is 0.1 m to about 100 m, the visibility of pure water.

The types, with the visibility of each, are in the [reference](../../reference/plugins/water-optics.md#water-optics-parameters).

## Which cameras show the change

The world can have the new visibility while a view still looks as in air:

| View | Shows the water |
|---|---|
| A camera with the [underwater camera plugin](underwater-camera.md#add-the-camera) | On `<topic>/underwater/image` only. Its plain `<topic>/image` stays as in air. |
| Any other color camera, and the 3D view in the Gazebo GUI | Only with the [`underwater_optics` model](underwater-camera.md#the-gui-view-and-every-camera-at-once) in the world |
| Depth, segmentation, thermal and lidar sensors | Never |

No world in `kai_gazebo` includes the `underwater_optics` model, and the BlueROV2's cameras have no underwater camera plugin. Add one or the other to see the change there.

A camera above the water sees as in air in every case. For other symptoms, see [Troubleshooting](../troubleshooting.md#the-underwater-image-is-the-same-as-the-plain-one).
