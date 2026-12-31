# Add an acoustic pinger and a receiver

Put an acoustic pinger in your own world, and give your own vehicle a receiver that reports the direction of each ping it hears. To see both working first, run [Locating pinger](../../tutorials/sensors/acoustic-pingers.md).

## Put a pinger in a world

The world needs the `gz-maritime-locator-pinger-world-system` plugin, which carries the pings. Every world in `kai_gazebo` has it; in a world without it, copy it from [`open_water.sdf`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/kai_gazebo/worlds/open_water.sdf).

`kai_gazebo` ships `model://acoustic_pinger`: a spar buoy with the pinger
1.5 m under it, 30 kHz once a second with a max range of 300 m. The pinger takes
the name the model is included under, which scopes its `set` topic.

```xml
<include>
  <uri>model://acoustic_pinger</uri>
  <name>my_pinger</name>
  <pose>30 0 0 0 0 0</pose>
</include>
```

Change its settings, or the buoy's color, per include. This one, from the acoustic demo, is red and starts silent:

```{literalinclude} ../../../kai_gazebo/worlds/acoustic_demo.sdf
:language: xml
:start-at: <!-- The red buoy
:end-at: </include>
```

`experimental:params` needs SDFormat 1.9 or later, and a world that is also
read by plain XML tools should declare the prefix on its root,
`xmlns:experimental="http://sdformat.org/schemas/experimental"`.

A pinger can also go on any link of your own model, a buoy, a mooring or a
vehicle, with the plugin directly; an example and its main settings are in [Pinger settings](../../reference/plugins/locator-pinger.md#pinger-settings).

To switch a pinger on or off, or change a setting, while the simulation runs:

```bash
gz topic -t /world/default/locator_pinger/my_pinger/set -m gz.msgs.Param \
  -p 'params {key: "active" value {type: BOOLEAN bool_value: true}}'
```

The same from ROS 2 needs a bridge entry for each pinger's topic, as in [`acoustic_demo_bridge.yaml`](https://github.com/HonuRobotics/gz-maritime/blob/lyrical/kai_custom_vehicle/config/acoustic_demo_bridge.yaml).

## Give your vehicle a receiver

To mount a ready made one without editing the vehicle, use `model://hydrophone_array` as an [accessory](../own-vehicle/accessories.md). To build one into the vehicle, follow the steps here.

The receiver follows the [sensor pattern](../own-vehicle/sensors.md#the-pattern): a frame
in the URDF, a tiny link in the model, a `<frame_id>` with the instance
name and a bridge entry. The custom USV hangs its hydrophone on a pole,
0.3 m below the waterline (its `base_link` is on the waterline), so it
stays in the water as the boat rolls:

```{literalinclude} ../../../kai_custom_vehicle/models/custom_usv/model.sdf.xacro
:language: xml
:start-at: <xacro:sensor_link sensor_name="acoustic_receiver"
:end-at: </xacro:sensor_link>
```

Bridge the readings and the retuning topic:

```{literalinclude} ../../../kai_custom_vehicle/config/ros_gz_bridge.yaml.in
:language: yaml
:start-at: "# Acoustic receiver"
:end-before: "- ros_topic_name: /@name@/navsat"
```

What the receiver publishes, and when it hears a ping, is in [Acoustic locator pingers](../../reference/plugins/locator-pinger.md). To keep the range from a receiver, see [What gives a range away](../../explanation/locator-pinger.md#what-gives-a-range-away).

## Check that the receiver hears the pinger

The examples use a vehicle named `my_boat`, a pinger named `my_pinger` and a world named `default`. Put in your own names.

```bash
ros2 topic echo /my_boat/acoustic_receiver
```

One message arrives per ping, so once a second for `model://acoustic_pinger`. In each one:

- `frame_id` is your hydrophone's frame.
- `frequency` is the pinger's, in Hz.
- `valid` is true.
- `bearing` and `elevation` are the direction of the pinger, in radians. A pinger to port of a receiver that faces forward has a positive bearing, and one deeper than the receiver has a negative elevation.

[Readings](../../reference/plugins/locator-pinger.md#readings) describes the message in full.

### Check the bearing

Get the pose of the vehicle and the position of the pinger:

```bash
gz model -m my_boat -p
gz topic -e -n 1 -t /world/default/locator_pinger/pingers
```

For a receiver that faces forward on a level vehicle, the bearing is `atan2(dy, dx) - yaw`, wrapped to ±π, where `dx` and `dy` are the pinger's position minus the vehicle's. With the custom USV at (0, 10) and a yaw of 1.57, and a pinger at (30, 0), that is `atan2(-10, 30) - 1.57 = -1.89`: to starboard and a little behind. A reading in that setup gave -1.90.

Compare several readings, since the custom USV's settings add 0.03 rad of noise and make 2 % of the bearings random. An error that stays the same, such as 1.57 or a flipped sign, points to the orientation of the sensor's link.

### If nothing arrives

Listen on the Gazebo side first:

```bash
gz topic -e -t /my_boat/acoustic_receiver
```

If readings arrive here but not in ROS 2, the fault is in the bridge: compare the topic names and types of its entry with [the ones above](#give-your-vehicle-a-receiver).

If Gazebo is silent too, look at the pinger list from [Check the bearing](#check-the-bearing), and at the `receivers` topic beside it, which lists each receiver with its topic and band:

| Cause | Check |
|---|---|
| The world has no locator pinger system | Neither list is published. Add it, as in [Put a pinger in a world](#put-a-pinger-in-a-world). |
| The pinger or the receiver did not load | It is missing from its list. |
| The pinger is inactive | Its `active` is false. [Switch it on](#put-a-pinger-in-a-world). |
| The frequencies do not match | The pinger's `frequency` is more than half the receiver's `bandwidth` away from the receiver's `frequency`. |
| Out of max range | The distance is more than the pinger's `max_range`. With `<dropout_start>` set, some pings are lost before that. |
| The receiver or the pinger is out of the water | The pinger's `z` in the list, or the vehicle's `z` plus the height of the receiver on it, is above the world's `<water_level>`, 0 by default. |

The full set of conditions is in [When a ping is heard](../../reference/plugins/locator-pinger.md#when-a-ping-is-heard).
