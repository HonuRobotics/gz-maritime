# Fog and rain

A camera on the water rarely has a clear day. Give the world its air, and
every camera sees through it: far things fade into the fog, and rain falls
in front of them.

## Give a world its air

Add the atmosphere system to the world, with the renderer that draws it
(the same `underwater_optics` model that draws the water, so the world
needs its water optics too):

```xml
<plugin filename="gz-maritime-atmosphere-system"
        name="gz::sim::maritime::Atmosphere">
  <visibility>300</visibility>
</plugin>
<include>
  <uri>model://underwater_optics</uri>
</include>
```

`<visibility>` is how far you can see, in metres: a black buoy at that
range is only just told from the horizon. 0, the default, is no fog.

| If the day is | Try |
|---|---|
| Hazy | `<visibility>5000</visibility>` |
| Misty | `<visibility>1500</visibility>` |
| Foggy | `<visibility>300</visibility>` |
| Thick fog | `<visibility>80</visibility>` |

`<fog_colour>` is what far things fade to, `r g b`: a light grey by
default; darker for an overcast evening.

## Make it rain

```xml
<rain_rate>20</rain_rate>
```

in the same plugin, in mm/h: 2 is light rain, 10 moderate, 50 a downpour.
Rain is drawn as streaks in front of everything, and it hides far things
as fog does.

The drops on a camera's lens are another package's: see
[Rain on the lens](lens-drops.md). A lens with no `<rain_rate>` of its own
takes the world's, so the air and the lens agree.

## Change it while the world runs

```bash
gz topic -t /world/default/atmosphere/set -m gz.msgs.Param -p '
  params {key: "visibility" value {type: DOUBLE double_value: 150}}
  params {key: "rain_rate" value {type: DOUBLE double_value: 30}}'
```

```bash
gz topic -e -t /world/default/atmosphere_info -n 1
```

prints what the air is now. The
[reference](../reference/launch-and-world.md#atmosphere-parameters) has
every element.

## What is and is not drawn

Every ogre2 camera above the water, and the GUI's view: models, the site
and its sky dome, and the water's surface, whose reflection fades to the
fog too. A camera under the water sees the water, not the air. A sky that
is not a model (a world's `<sky>`) is not fogged, and lidars do not see
the weather.
