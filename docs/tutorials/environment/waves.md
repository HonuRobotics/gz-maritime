# Waves

Float a BlueBoat on the waves, and change them with the sea state while the simulation runs. It starts from a [built workspace](../setup.md).

At the end the boat has ridden a slight sea and a rough one, and rests on still water.

Run every command in a terminal where you sourced `~/maritime_ws/install/setup.bash`.

## Start the boat on the waves

```bash
ros2 launch blueboat_gazebo sim.launch.xml \
  world:=$(ros2 pkg prefix --share blueboat_gazebo)/worlds/blueboat_waves.sdf
```

The world starts at sea state 3, a slight sea. The boat heaves, pitches and rolls with the waves, typically about 0.35 m above and below the still water level.

## Make it rougher

From a second terminal, set sea state 5, a rough sea:

```bash
gz service -s /world/blueboat_waves/wave/set_parameters --reqtype gz.msgs.Param \
  --reptype gz.msgs.Boolean --timeout 2000 \
  --req 'params {key: "sea_state" value {type: INT32 int_value: 5}}'
```

The service replies `data: true` and the waves build over a few seconds. The boat now moves nearly 1 m above and below it.

## Return to still water

Send the same command with `int_value: 0`. The sea flattens and the boat comes to rest at its waterline.

The sea state is a WMO code from 0 to 9. In this world, use 0 to 6; past 6 the waves have the height the code says but are too short and steep, because the longest ones do not fit the [tile of sea](../../reference/plugins/waves.md#the-period-of-the-fft-sea) that is simulated.

## In the other worlds

The same service changes the sea in the [worlds with a drawn sea](../../reference/worlds.md), where the world's name is `default`. With the custom USV from [First simulation](../first-simulation.md) running, set sea state 3:

```bash
gz service -s /world/default/wave/set_parameters --reqtype gz.msgs.Param \
  --reptype gz.msgs.Boolean --timeout 2000 \
  --req 'params {key: "sea_state" value {type: INT32 int_value: 3}}'
```

In these worlds vehicles float on the flat water level, so the waves pass through the hulls instead of lifting the boats. That is expected for now; see [Waves and physics today](../../explanation/waves.md#waves-and-physics-today).

To start a world at a sea state of your own, see [Before a run: the world file](index.md#before-a-run-the-world-file).

Next:

- [Wind](wind.md)
- [Waves](../../explanation/waves.md): the wave models and their limits.
- [Launch and worlds](https://honurobotics.github.io/bluerobotics_models/lyrical/vehicles/blueboat/running.html#on-the-waves): how the BlueBoat rides the waves.
