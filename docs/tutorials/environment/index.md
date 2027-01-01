# Environmental forcing

The waves, the wind and the ocean current belong to the world, and every vehicle in it meets the same ones. Each is set in the world file before a run, and can be changed while the simulation runs.

- [Waves](waves.md): a BlueBoat on synthetic waves, as the sea gets rougher and calmer.
- [Wind](wind.md): forces on the custom USV, with the output of its anemometer (wind sensor).
- [Current](current.md): a custom USV drifting with the current, beside a moored one.

The water's visibility changes the same way: see [Change the underwater visibility](../../how-to/sensors/underwater-visibility.md).

```{toctree}
:hidden:
:maxdepth: 1

waves
wind
current
```

How each one is changed:

| | Waves | Wind | Current |
|---|---|---|---|
| Main setting | Sea state, a WMO code from 0 to 9 | Speed and direction, with gusts | Speed and direction |
| Direction | Always toward +x with the default wave model | Where it comes from: 270 blows east | Where it sets toward: 90 flows east |
| In the world file | [Wave plugin](../../reference/plugins/waves.md#wave-parameters) | [Wind plugin](../../reference/plugins/wind.md#wind-parameters) | [Ocean current plugin](../../reference/plugins/ocean-current.md#ocean-current-parameters) |
| While running, from Gazebo | Service `/world/default/wave/set_parameters` | Topic `/world/default/wind/set` | Topic `/world/default/ocean_current/set` |
| While running, from ROS 2 | Not bridged | The same topic | The same topic |
| Gazebo panel | None | Wind | Ocean current |

Directions are in degrees clockwise from north. `default` is the world's name, which every world in `kai_gazebo` has.

## Before a run: the world file

Each of the three is one plugin in the world file. To start with conditions of your own, copy a world:

```bash
cp $(ros2 pkg prefix --share kai_gazebo)/worlds/open_water.sdf ~/my_world.sdf
```

In the copy, change the values inside the plugins. For a 10 m/s wind from the west:

```xml
<plugin filename="gz-maritime-wind-system" name="gz::sim::maritime::Wind">
  <speed>10</speed>
  <direction>270</direction>
  <!-- ... -->
</plugin>
```

Then launch it:

```bash
ros2 launch kai_custom_vehicle sim.launch.xml world:=$HOME/my_world.sdf
```

To repeat the same conditions in every run, give a wind with gusts a `<seed>` other than 0, since by default the gusts differ each time. The waves repeat by default.

What else a world needs is in [Bring your own world](../../how-to/own-world.md).

## During a run: named parameters

A change while the simulation runs is a message with the parameters to change, by name. The names are those in the world file, and anything the message leaves out keeps its value. Not every parameter can be changed this way; the reference pages in the table link to the full list.

A change lasts until the next one. A reset of the world puts the wind, the current and the water back to the world file's; the waves keep the change, though the drawn sea can go back. Make the change again after a reset. A reset also removes any vehicle spawned after the world started, so spawn it again.

## The Gazebo panels

Every world in `kai_gazebo` docks three panels on the right of the Gazebo GUI for the wind and the current: **Ocean current**, **Wind** and **Scenarios**. They need no ROS: they work the same with `gz sim` on its own and with every launch.

```{figure} ../../how-to/images/wind-and-current.jpg
:alt: The open water world with cyan current trails and magenta wind trails streaming across the water toward the landing pad, and the Ocean current panel on the right with its compass

Flow trails: a 0.5 m/s current setting 060 (cyan) and a 10 m/s wind from
250 with direction gusts (magenta), drifting across the water.
```

The Ocean current and Wind panels work alike:

- **The compass** steers the field by hand. Drag the arrow to turn the flow; move the slider, or turn the mouse wheel over the compass, for its speed. The arrow points where the air or the water goes, whatever convention the numbers follow.
- **The fields** set it exactly. Edit them and press **Apply**. The panel sends only the values you changed, as one message on the topic in the table, and the line beside **Apply** says whether the world took the change.
- **Show** draws the field on the water. **Trails** are a few hundred particles that drift with the field and leave short trails that fade behind them, in a soft disc around the world's origin. **Arrows** are a grid of arrows. **Off** is the default. Both are colored by speed, from still to the **top speed** shown on the legend, and are sampled from the world with the same code the vehicles use.
- **On the vehicles** draws what each vehicle meets, on every model that is not static and has a link, so a floating buoy counts too. The arrows are drawn twice, flat and upright, so they read from above and from a camera low over the water.

```{figure} ../../how-to/images/what-the-boat-feels.jpg
:alt: A drifting box and a moored box on the water; the moored one carries a white arrow for the current flowing past it and a magenta arrow for the apparent wind, the drifting one only a magenta arrow and a white track behind it; a striped orange and white wind sock flies on the landing pad

A moored boat (front) feels the whole current and the wind; a drifting one
feels only the wind, and leaves its track. The wind sock on the landing pad
flies downwind.
```

The panels' limits, messages, colors and defaults are in [GUI panels](../../reference/gui-panels.md). To add them to a world of your own, see [Adding the panels to a world](../../reference/gui-panels.md#adding-the-panels-to-a-world).

## Run the scenarios and the demo

The **Scenarios** panel steers the wind and the current together to named conditions in one click, through the same steering as the compasses: Calm, Tidal ebb, Fresh breeze and Squall. Their values are in [GUI panels](../../reference/gui-panels.md#scenarios).

**Demo** steps through them in order, staying on each a while (12 to 25 s
of simulation time) and starting again after the last: leave it running on
a stand or during a talk. It follows simulation time, so pausing the world
pauses it.
