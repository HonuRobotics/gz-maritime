# GUI panels

Four panels in the Gazebo GUI show and change the ocean current, the wind and the acoustic pingers while the simulation runs.

- Ocean current and Wind, used in [Change and see the wind and the current](../tutorials/environment/wind-and-current.md).
- Scenarios, used in [the same tutorial](../tutorials/environment/wind-and-current.md#run-the-scenarios-and-the-demo).
- Acoustics, used in [Find an acoustic pinger](../tutorials/sensors/acoustic-pingers.md#see-them-in-the-gui).

## Ocean current and Wind

### Steering

The panel steers the field to where you point in small steps, the direction
the short way around, no faster than the current at 0.5 m/s and 90° a
second, the wind at 5 m/s and 90° a second of wall clock, so the trails,
the vehicles and the numbers under the compass turn smoothly. Each step is
still a step for the server: it is not a ramp of the field in simulation
time, and steps sent while the world is paused all land when it runs again.
If something else changes the field while a panel steers it (another
panel, a second GUI, `gz topic` or ROS), the panel stops and says so.

### Fields and Apply

The convention of each field is in [Ocean current](plugins/ocean-current.md#direction-and-units) and [Wind](plugins/wind.md#direction-and-units).

Type a decimal with a point or a comma, `1.5` or `1,5`, whatever your
system's language. A field you typed in keeps its text while the world moves, until you press
**Apply**, or until you steer the field or press a scenario, which drops it.
The world applies a message whole or not at all, and the line beside
**Apply** says which:

| Status | Meaning |
|---|---|
| Steering... | The panel is stepping the field to where the compass points. |
| Stopped steering | Something else changed the field while the panel steered it: another panel, a second GUI, `gz topic` or ROS. The panel left it there. |
| Applied. | The world took the change. |
| Not applied | The world kept its values: a value out of range, or refused by the model. The server's log says why. |
| Not sent: ... is not a number | A field holds something that is not a number; nothing was sent. |
| Not sent: nothing is listening | Nothing listened on the topic yet, as just after the GUI starts; press Apply again in a moment. |

The fields always show the world's values, whoever changed them last: the
panel, `gz topic` or ROS. A world without a wind or an ocean current system
says so in that panel. The reference height, the roughness length and the
rest stay in the world file; see the
[wind](plugins/wind.md#wind-parameters) and
[ocean current](plugins/ocean-current.md#ocean-current-parameters)
parameters.

### Drawing

- **Trails:** the current's particles move eight times faster than the water, so
  a slow current still visibly flows; the wind's move at its own speed.
- **Arrows:** the current's 4 m long per m/s, the wind's
  0.3 m.

The colors run from still to the **top speed** shown on the
legend: the water from deep blue through cyan to white (1 m/s by default),
the air from indigo through magenta and orange to yellow (20 m/s). The
current is drawn just above the water level; the wind at a height above
the water, 3 m by default, and sampled at that height, so the profile with
height shows. Change the area's side, the arrows' spacing and the wind's
height in the panel.

### On the vehicles

What each arrow shows is in [See what each vehicle meets](../tutorials/environment/wind-and-current.md#see-what-each-vehicle-meets).

The GUI only sees the vehicles' poses, so their velocity is estimated from how
those change. The arrows are a picture, not the forces: the hydrodynamics
asks the current at its link origin (or at its `<center_of_pressure>`),
marked shapes at the center of each wet part, and the windage at each marked shape.

## Scenarios

The panel steers the current and the wind to these presets.

| Preset | Current | Wind |
|---|---|---|
| Calm | slack | still |
| Tidal ebb | 0.8 m/s setting 225° | 3 m/s from 200°, light gusts |
| Fresh breeze | 0.3 m/s setting 090° | 10 m/s from 270°, gusts of 2 m/s and 10° |
| Squall | 0.5 m/s setting 135° | 18 m/s from 300°, gusts of 5 m/s and 25° |

## Acoustics

What the panel lists and draws is in [See them in the GUI](../tutorials/sensors/acoustic-pingers.md#see-them-in-the-gui).

When turned on, the reach and the pings are drawn on the water, where a boat's
hydrophone listens. For a vehicle under the water, pick **a depth** or **a
receiver's depth** in the panel: the circles are then cut at that depth, or
at the receiver's, following it, which is the slice the vehicle really
hears in. A pinger 10 m down with a 20 m reach covers 17 m around it at the
surface but the full 20 m at its own depth. Pick **spheres, in 3D** to see
the whole of it: the reach as a wireframe sphere and each ping as a sphere
growing out of the pinger, cut at the water. Drawn under the water, they are
behind the animated sea: look from an underwater camera, or hide the water.

## Adding the panels to a world

Add any of the panels to the world's `<gui>` block; every element but
the `filename` is optional:

```xml
<plugin filename="OceanCurrentPanel" name="Ocean current">
  <gz-gui>
    <title>Ocean current</title>
    <property type="string" key="state">docked</property>
  </gz-gui>
  <display>trails</display>  <!-- off, arrows or trails -->
  <max_speed>1</max_speed>   <!-- m/s of the last color, and the slider's span -->
  <extent>40</extent>        <!-- side of the area, m -->
  <spacing>5</spacing>       <!-- between two arrows, m -->
  <center_x>0</center_x>     <!-- center of the area -->
  <center_y>0</center_y>
  <scale>4</scale>           <!-- m of arrow per m/s -->
  <particles>400</particles> <!-- trails -->
  <trail_length>8</trail_length>
  <lifetime>6</lifetime>     <!-- s a particle lives, at most -->
  <speedup>8</speedup>       <!-- particles move this many times the flow -->
</plugin>

<plugin filename="WindPanel" name="Wind">
  <gz-gui>
    <title>Wind</title>
    <property type="string" key="state">docked</property>
  </gz-gui>
  <display>trails</display>
  <height>3</height>             <!-- m above the water -->
  <on_vehicles>true</on_vehicles>
  <wind_sock>9.6 -9.6 1</wind_sock>  <!-- a pole's foot; repeat it -->
  <sock_height>3</sock_height>
</plugin>

<plugin filename="ScenarioPanel" name="Scenarios">
  <gz-gui>
    <title>Scenarios</title>
    <property type="string" key="state">docked</property>
  </gz-gui>
  <demo>false</demo>             <!-- start the demo with the world -->
  <!-- Presets of your own replace the built in ones: -->
  <preset name="Spring tide" dwell="30">
    <current speed="1.2" direction="200"/>
    <wind speed="6" direction="180" speed_gust="1" direction_gust="10"/>
  </preset>
</plugin>
```

`<on_vehicles>` works on the ocean current panel too.

The wind panel takes the same elements as the current panel, with its own
defaults (20 m/s top speed, 0.3 m per m/s, 4 s lifetime, no speed-up). The
drawing goes through Gazebo's `MarkerManager`, which every world in `kai_gazebo` loads;
a world of your own needs it in its `<gui>` too. All four panels are also in the
GUI's plugin menu (top right, for example **Ocean Current Panel** and **Wind Panel**)
for a world that does not list them. The package `gz_maritime_gui` installs
them and puts their folder on `GZ_GUI_PLUGIN_PATH` when the workspace is
sourced.
