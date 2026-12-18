# Use your own world

Any launch file here takes `world:=`, with a file name found on Gazebo's
resource path or a full path:

```bash
ros2 launch kai_custom_vehicle sim.launch.xml world:=/path/to/my_world.sdf
```

The easiest start is a copy of `open_water.sdf`, or of one of the four
[site worlds](../tutorials/worlds/site-worlds.md), which add a terrain to the same contract:

```bash
cp $(ros2 pkg prefix --share kai_gazebo)/worlds/open_water.sdf my_world.sdf
```

## What a world needs

| Piece | Why | In `open_water.sdf` |
|---|---|---|
| Physics, user commands and scene broadcaster systems | Physics, spawning models, and the GUI view | `gz-sim-physics-system`, `gz-sim-user-commands-system`, `gz-sim-scene-broadcaster-system` |
| **The gz-maritime buoyancy system** | Floats the collisions vehicles mark | `gz-maritime-buoyancy-system` |
| A wave source | The moving sea: its state, the `set_parameters` service, and `<tiles_radius>` for how far the sea is drawn | `gz-sim-waves-fft-system` (or `gz-sim-waves-gerstner-system`) |
| The `water_surface` model | Draws the sea | `<include><uri>model://water_surface</uri></include>` |
| Sensor systems | IMU, magnetometer, GPS and rendered sensors | see [Add sensors](../tutorials/own-vehicle/sensors.md#what-the-world-provides) |
| The water's optics | What the water does to light, for underwater cameras and the underwater rendering | `gz-maritime-water-optics-system` with `<jerlov>IB</jerlov>`; see [Underwater camera](sensors/underwater-camera.md) |
| `<spherical_coordinates>` | GPS origin and magnetic field location | Portuguese Ledge, Monterey Bay |

Leave out what you don't need. A world without waves, for example, still
floats vehicles; it just draws no sea.

## The buoyancy system

```xml
<plugin filename="gz-maritime-buoyancy-system"
        name="gz::sim::maritime::Buoyancy">
  <graded_buoyancy>
    <default_density>1025</default_density>
    <density_change>
      <above_depth>0</above_depth>
      <density>1</density>
    </density_change>
  </graded_buoyancy>
  <enable_by_default>false</enable_by_default>
</plugin>
```

Read it as: seawater (1025 kg/m³) everywhere, except above z = 0, where there
is air (1 kg/m³). `<enable_by_default>false</enable_by_default>` means the
world floats nothing on its own: only the collisions vehicles mark with
`gz:buoyancy="true"` displace water.

Marked collisions float in every mode. The tags only decide what happens to
the **unmarked** ones:

| `<enable>` list | `<enable_by_default>` | Unmarked collisions |
|---|---|---|
| none | not set | **All float.** Every collision of every model, as in stock Gazebo. |
| present | not set | The listed models or links float. |
| none | `false` | **None float.** Only marked collisions do. Recommended. |
| present | `true` | All float; the list changes nothing. |

The recommended mode is the one that needs to know nothing about your
vehicles. The `<enable>` list still works, for a vehicle whose model you can't
edit, and takes names as spawned: `<enable>blueboat::hull_displacement</enable>`.

This is Gazebo's own buoyancy system plus the marked-collision change
([gz-sim 229ec07e](https://github.com/gazebosim/gz-sim/commit/229ec07e673b6317fec57af50fd652bcd9bde0ed)),
carried by `gz_buoyancy` until a Gazebo release ships it. When it does, the
plugin line becomes `gz-sim-buoyancy-system` / `gz::sim::systems::Buoyancy`
and nothing else changes.

## The water's optics

Every shipped world sets its water with a Jerlov type, the site's: `IB`
for open ocean, `1C` for a clear coast, `3C` for a harbour or a lake, `5C`
for a murky lake, `I` for a pool. Pick the one closest to yours, or give a
`<visibility>` in metres:

```xml
<plugin filename="gz-maritime-water-optics-system"
        name="gz::sim::maritime::WaterOptics">
  <jerlov>3C</jerlov>
</plugin>
```

It applies everywhere below the water level (z = 0 by default), indoors
too. Without it, the world has clear water. Cameras see through it only
with the underwater camera plugin, or with `model://underwater_optics` in
the world, which draws it in the GUI and in colour cameras (RGBD
included). Depth, segmentation, thermal and lidar sensors stay as they
are, by design, and orthographic cameras are drawn as in air.

## The world name

The wave service includes the world's name:
`/world/<name>/wave/set_parameters`. Every world shipped here is named
`default`, whatever its file is called, so the commands in these docs work
on all of them. Keep that name in your own world and they will work there
too; if you pick another, commands you type yourself have to use it. The
launch files don't care either way.

## Adding a seabed

For shallow water, or an underwater vehicle working near the bottom, add a
static model under the water:

```xml
<model name="seabed">
  <static>true</static>
  <pose>0 0 -20 0 0 0</pose>
  <link name="link">
    <collision name="collision">
      <geometry><box><size>200 200 1</size></box></geometry>
    </collision>
    <visual name="visual">
      <geometry><box><size>200 200 1</size></box></geometry>
    </visual>
  </link>
</model>
```

It doesn't float, because nothing marks its collision.

Next: [Troubleshooting](troubleshooting.md).

## The BlueBoat and BlueROV2 in your world

The composed model needs two things from the world: **graded buoyancy**
(water below z = 0, `gz-sim-buoyancy-system` enabled on the vehicle's
displacement link: `<enable>blueboat::hull_displacement</enable>` for the
boat, `<enable>bluerov2::buoyancy_displacement</enable>` for the ROV;
enabling the whole model also works, with warnings about the parts'
non box collisions) and, for the rendered sensors, `gz-sim-sensors-system`
with the ogre2 render engine. The simplest start is a copy of the
vehicle's water world, which holds both plugin blocks
(`blueboat_water.sdf` / `bluerov2_water.sdf`):

```bash
cp $(ros2 pkg prefix --share blueboat_gazebo)/worlds/blueboat_water.sdf my_world.sdf
```

For a current, add gz-maritime's ocean current system. The vehicles' damping
is gz-maritime's Hydrodynamics, which damps against the water, so they drift
with it; without the system the water is slack and nothing changes:

```xml
<plugin filename="gz-maritime-ocean-current-system"
        name="gz::sim::maritime::OceanCurrent">
  <speed>0.5</speed>
  <direction>90</direction>
</plugin>
```

`<speed>` is in m/s and `<direction>` is the direction it sets towards, in
degrees clockwise from north: 90 sets east. Change it while the world runs on
`/world/<world>/ocean_current/set`:

```bash
gz topic -t /world/blueboat_water/ocean_current/set -m gz.msgs.Param \
  -p 'params { key: "direction" value { type: DOUBLE double_value: 0 } }'
```

A world running gz-maritime's buoyancy system needs no `<enable>` entry:
the displacement collisions are marked, so the vehicle floats under any
spawn name ([Marked for any world](https://honurobotics.github.io/bluerobotics_models/lyrical/design/buoyancy.html#marked-for-any-world)).

### Include the default model

Sourcing the workspace puts the package's models directory on
`GZ_SIM_RESOURCE_PATH`, so `model://blueboat` resolves:

```xml
<include>
  <uri>model://blueboat</uri>
  <name>blueboat</name>
  <pose>0 0 0.05 0 0 0</pose>
</include>
```

### Spawn at runtime

```bash
ros2 run ros_gz_sim create -world <your_world> -name blueboat -z 0.05 \
  -file $(ros2 pkg prefix --share blueboat_gazebo)/models/blueboat/model.sdf
```

### Use the stock launch with your world

```bash
ros2 launch blueboat_gazebo sim.launch.xml world:=/path/my_world.sdf
```

spawns the boat (default or a `config_file:=` custom) into it and starts the
bridge and `robot_state_publisher`.

### With a custom config

Generate the model first and point at it instead of the installed one:

```bash
ros2 run blueboat_gazebo configure_vehicle.py --config my_vehicle.yaml --out-dir ~/my_models/blueboat
```

See [Configure an installed vehicle](https://honurobotics.github.io/bluerobotics_models/lyrical/design/binary-install.html).

