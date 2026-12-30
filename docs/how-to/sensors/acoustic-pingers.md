# Add an acoustic pinger and a receiver

Put an acoustic pinger in your own world, and give your own vehicle a receiver that reports the direction of each ping it hears. To see both working first, run [Locating pinger](../../tutorials/sensors/acoustic-pingers.md).

## Put a pinger in a world

`kai_gazebo` ships `model://acoustic_pinger`: a spar buoy with the pinger
1.5 m under it, 30 kHz once a second with a max range of 300 m. The pinger takes
the name the model is included under, which scopes its `set` topic.
Change its settings, or the buoy's color, per include:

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

## Give your vehicle a receiver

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
