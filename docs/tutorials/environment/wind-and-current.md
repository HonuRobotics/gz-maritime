# Change and see the wind and the current

Change the wind and the ocean current while the simulation runs, and see what they do at a vehicle. The tutorial starts after [First simulation](../first-simulation.md).

By the end the current and the wind stream across the water as trails, Gazebo draws the water and the wind the boat meets, and a demo steps through four conditions: Calm, Tidal ebb, Fresh breeze and Squall.

Every world in `kai_gazebo` docks these three panels on the right of the Gazebo GUI:
**Ocean current**, **Wind** and **Scenarios**. The first two show their
field as the world has it now, let you steer it by hand or set it exactly,
draw it on the water as flow trails or arrows colored by speed, and show
the water and the wind each vehicle meets; the wind panel also flies wind
socks. The third steers both fields to named conditions and runs a demo. They need no ROS:
they work the same with `gz sim` on its own and with every launch.

```{figure} ../../how-to/images/wind-and-current.jpg
:alt: The open water world with cyan current trails and magenta wind trails streaming across the water towards the landing pad, and the Ocean current panel on the right with its compass

Flow trails: a 0.5 m/s current setting 060 (cyan) and a 10 m/s wind from
250 with direction gusts (magenta), drifting across the water.
```

## Start the simulation

```bash
ros2 launch kai_custom_vehicle sim.launch.xml
```

The custom USV floats in the open water world, with the panels on the right.

## Steer them by hand

The compass at the top of each panel draws the flow, where the air or the
water goes, whatever convention the numbers follow:

- **Drag the arrow** to turn the flow;
- **move the slider**, or turn the mouse wheel over the compass, for its
  speed.

How fast it steers, and when it stops, is in [GUI panels](../../reference/gui-panels.md#steering).

## Set them exactly

Each panel keeps its field's own convention:

- **Ocean current:** speed (m/s), the direction it **sets towards** in
  degrees clockwise from north (90 flows east), and the water level (m).
- **Wind:** speed (m/s) at the wind's reference height, the direction it
  **comes from** in degrees clockwise from north (270 blows east), and the
  gusts: the standard deviation of the speed (m/s) and of the direction
  (degrees), and their correlation times (s).

A wind from 270 and a current setting 090 both go east; their compasses
agree even though their numbers do not.

Edit the fields and press **Apply**. The panel sends only
the values you changed, as one message on `/world/default/ocean_current/set`
or `/world/default/wind/set`, the same topics `gz topic` and ROS use. The line beside **Apply** says whether the world took the change; its messages are in [GUI panels](../../reference/gui-panels.md#fields-and-apply).

## Draw them on the water

**Show** picks how a panel draws its field on the water:

- **Trails:** a few hundred particles drift with the field and leave short
  trails that fade behind them, in a soft disc around the world's origin.
  Gusts sweep through the wind's trails; turn the current and its trails
  swing.
- **Arrows:** a grid of arrows.
- **Off**, the default, so the scene looks as it always did.

Both are colored by speed, from still to the **top speed** shown on the
legend. They are the field as the vehicles feel it, sampled from the world with the same
code, so a current model that varies with place shows its pattern. The colors, heights and sizes, and their defaults, are in [GUI panels](../../reference/gui-panels.md#drawing).

## See what each vehicle meets

Tick **On the vehicles** in a panel to draw, on every vehicle (every model
that is not static and has a link, so a floating buoy counts too), the water
at its origin and the wind 2 m above it:

- **Ocean current:** the water flowing past its hull at its origin, a solid
  arrow 1 m above it: the current there, taken at the water level, less the vehicle's velocity over
  the ground. A boat
  drifting with the current has none; a moored one, or one holding station,
  shows the whole current. Also its track over the ground, fading over the
  last 30 s, and a line along its heading, so a boat crabbing in a current
  shows its track and its heading apart.
- **Wind:** the apparent wind, a solid arrow 2 m above it: the wind there
  less the vehicle's velocity, the wind a sailor on board would feel.

The arrows are colored by speed like the field, and drawn twice, flat and
upright, so they read from above and from a camera low over the water. How they are estimated, and how they differ from the forces, is in [GUI panels](../../reference/gui-panels.md#on-the-vehicles).

```{figure} ../../how-to/images/what-the-boat-feels.jpg
:alt: A drifting box and a moored box on the water; the moored one carries a white arrow for the current flowing past it and a magenta arrow for the apparent wind, the drifting one only a magenta arrow and a white track behind it; a striped orange and white wind sock flies on the landing pad

A moored boat (front) feels the whole current and the wind; a drifting one
feels only the wind, and leaves its track. The wind sock on the landing pad
flies downwind.
```

## Read a wind sock

The wind panel flies a striped wind sock at each `<wind_sock>` the world
places (the open water world has one on the landing pad). A sock points
where the wind goes and droops in light air: down by 80° in calm, straight
out from 7.7 m/s (15 knots) up, and swinging with the gusts, sampled where
it flies. **Wind socks** in the wind panel turns them off.

## Run the scenarios and the demo

The **Scenarios** panel steers both fields to named conditions in one click,
through the same steering as the compasses: Calm, Tidal ebb, Fresh breeze and Squall. Their values are in [GUI panels](../../reference/gui-panels.md#scenarios).

**Demo** steps through them in order, staying on each a while (12 to 25 s
of simulation time) and starting again after the last: leave it running on
a stand or during a talk. It follows simulation time, so pausing the world
pauses it.

To add the panels to a world of your own, see [Adding the panels to a world](../../reference/gui-panels.md#adding-the-panels-to-a-world).
