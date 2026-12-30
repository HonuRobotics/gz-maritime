# Competition worlds

gz-maritime ships six competition worlds. Five are real venues: the three
sites of the Virtual RobotX competition (VRX), the one of the Virtual Ocean
Robotics Challenge (VORC), and Marina Bay in Singapore, where the Maritime
RobotX Challenge 2026 is held. The sixth is an indoor competition pool, the aquatic center.

All of them keep the same world contract as `open_water.sdf`
([Worlds](worlds.md)), so every launch file, spawn command and service works on
them unchanged. To try a few, follow
the [Competition worlds tutorial](../tutorials/worlds/site-worlds.md).

## What the competition sites share

- **The shore is solid where it matters.** The sites collide through boxes,
  which every physics engine handles cheaply: the shore within 900 m of the
  origin, the land within 250 m, the piers, breakwaters and moored boats
  within 700 m and the buildings within 450 m (500 m at Marina Bay). Farther
  out there is nothing to hit. The water has no floor: a sinking vehicle
  keeps sinking, as on open water.
- **The water is one model.** The site worlds place the water surface model once, at the center of their
  water, and size the drawn sea with `<tiles_radius>` in their wave source:
  the model draws that many 200 m tiles around itself in every direction,
  sharing one wave field, and the terrain hides them wherever there is land.
  Open water keeps the model's own radius, a 1 km square. The sites' water
  models also fade the waves out over the last tile (`<fadeEdges>`), and those
  of the VRX and VORC sites carry a shelter map (`<textures><shelterMap>`, with `<shelterOrigin>` and
  `<shelterSize>` in its `<parameters>`): a grayscale image over a world
  rectangle, white where the open sea's full waves reach, black against a
  quay. Buoyancy does not depend on any of that:
  vehicles float on the flat z = 0 plane everywhere.
- **The water is sheltered.** The water models of the VRX and VORC sites,
  which ship with `kai_gazebo`, carry a shelter map, the share of the open
  sea's waves that reaches each point: the full sea state offshore, less in
  a channel or a port, none against a quay, a bank or a beach. The waves
  also fade out over the last tile of the drawn sea, where a static water
  plane carries on. It changes only what is drawn. Marina Bay's water, a
  reservoir with little fetch, has none.
- **First use needs the network.** The sites come from
  [Gazebo Fuel](https://app.gazebosim.org/honurobotics) the first
  time they load; after that they are cached. Building gz-maritime needs no
  network.
- **Credits.** The sites are CC BY 4.0, built from OpenStreetMap (ODbL),
  Sentinel-2 cloudless imagery (CC BY 4.0), the AWS Terrain Tiles and Poly
  Haven skies (CC0); Marina Bay from OpenStreetMap and a Poly Haven sky. All are credited in `kai_gazebo/NOTICE`.

## Downloads, lite tiers and seabeds

| Site | World | Lite tier | Seabed |
|---|---|---|---|
| Sydney | `sydney_regatta.sdf`, about 12 MB | `sydney_regatta_lite.sdf`, about 4 MB | about 5 MB, modeled from the depth the venue publishes (5 m) and sloping up to the banks |
| Benderson Park | `benderson_park.sdf`, about 11 MB | `benderson_park_lite.sdf`, about 3 MB | about 5 MB, modeled from the depths the venue publishes (at least 3.5 m, dredged for rowing) and sloping up to the banks |
| Sand Island | `sand_island.sdf`, about 9 MB | `sand_island_lite.sdf`, about 5 MB | about 6 MB, from NOAA's topobathymetric model of Hawaii |
| La Spezia | `la_spezia.sdf`, about 14 MB | `la_spezia_lite.sdf`, about 7 MB | about 5 MB, from Regione Liguria's multibeam isobaths and the port's published depths |
| Marina Bay | `marina_bay.sdf`, about 11 MB, with the Flyer's wheel | `marina_bay_lite.sdf`, about 8 MB | about 4 MB, modeled from the reservoir's reported depths |

A lite world is a lighter tier of the same world, for CI,
integrated GPUs or many vehicles and cameras. Its collisions, coordinates
and systems are the same, so a vehicle behaves the same in both; it draws
less: coarse terrain, flat roofs, no trees, 2048 px ground and a 4096 px
sky, no shadows, and the animated water out to 900 m from the middle of
the water rather than 1.5 km (Sydney and Benderson Park) or 1.7 km (Sand
Island and La Spezia). Its site model is a separate download. Pass its file
as `world:=`. [Marina Bay](#marina-bay)'s lite tier differs, and its section
says how.

The seabed is optional, for underwater vehicles, sonars and DVLs, or a hull
grounding on the shallows. It is off by default; uncomment its include at
the end of the site's world file or its lite tier and the first launch
downloads it too. A DVL also needs `gz-sim-dvl-system`, which only
`robotx_2026.sdf` loads ([RobotX 2026](#robotx-2026)), and a `gz_sonar` sonar
needs `gz-maritime-sonar-system`, which none of them load
([Load the sonar system](../how-to/sensors/sonar-add.md#load-the-sonar-system)).

## Sydney International Regatta Centre

```{figure} ../how-to/images/sydney-regatta.jpg
:alt: A rowing lake seen from above its finish line, eucalypts on the banks and the Blue Mountains on the horizon

The Sydney Regatta world at its opening view.
```

The VRX venue from 2022 to 2024: the 2.3 km rowing course of the 2000
Olympics at Penrith Lakes, near Sydney, among the other lakes of the old
quarries, with the regatta centre's grandstand and towers, the Nepean River
and Penrith around it, and the Blue Mountains rising to the west. It
is built from open data. The world
keeps the VRX world's coordinates; the start point moves onto the course,
and the water is fresh, so buoyancy uses 1000 kg/m³.

| | |
|---|---|
| Launch | `ros2 launch kai_bringup simulation.launch.xml world:=sydney_regatta.sdf` |
| Start point | `x:=-532 y:=180 yaw:=0` |
| Water | A freshwater lake, flat and sheltered |
| Sea states | 0 to 2 |

A landing pad sits off the start point, for the X500 of the
[multi vehicle demo](../tutorials/worlds/several-vehicles.md), which runs here by default.

## Nathan Benderson Park

```{figure} ../how-to/images/benderson-park.jpg
:alt: A long rowing lake under cumulus clouds, its finish tower at the far end and Interstate 75 along its east bank

The Benderson Park world at its opening view.
```

The RobotX 2022 venue in Sarasota, Florida: the 2 km rowing lake with its
finish tower on the island at the north end, Interstate 75 along its east
bank and the wetlands and lakes of Lakewood Ranch around it. It is built
from open data. The lake runs
along y, so a vehicle at the origin heading 1.57 looks up the course. The
water is fresh, so buoyancy uses 1000 kg/m³.

| | |
|---|---|
| Launch | `ros2 launch kai_bringup simulation.launch.xml world:=benderson_park.sdf` |
| Start point | `x:=0 y:=0 yaw:=1.57` |
| Water | A freshwater lake, flat and sheltered |
| Sea states | 0 to 2 |

## Sand Island

The RobotX 2016 and 2018 venue in Honolulu, Hawaii: the Kalihi channel off
Sand Island, between Keehi Lagoon and Honolulu Harbor, with the container
terminal's cranes, the marinas, downtown Honolulu and the Koolau range
behind it, and the reef and the ocean to the south. It is built from open
data (OpenStreetMap, satellite imagery and elevation). The world keeps the VRX world's coordinates, but the start point has
moved onto the water: the VRX one is on Sand Island's shore as the map
draws it.

| | |
|---|---|
| Launch | `ros2 launch kai_bringup simulation.launch.xml world:=sand_island.sdf` |
| Start point | `x:=60 y:=120 yaw:=-2.76` |
| Water | The harbor channel and the open ocean, salt |
| Sea states | any; 0 to 3 in the channel |

The world starts at sea state 3, a slight sea. The sea state sets the open
ocean; a shelter map on the water scales the waves down where land, the
reef and the piers shelter it, so the channel stays calmer and the quays
calm (see
[What the competition sites share](#what-the-competition-sites-share)).

## La Spezia

```{figure} ../how-to/images/la-spezia.jpg
:alt: The port of La Spezia from over the gulf, terracotta roofs climbing wooded hills, quay cranes and marinas

The La Spezia world at its opening view, from over the gulf.
```

The VORC 2020 venue: the port of La Spezia, Italy, at the head of its gulf,
with the city's terracotta roofs climbing the wooded hills, the naval
arsenal, the container terminal and its cranes, and marinas packed with
boats. It is built from open data. The world
keeps the VORC world's coordinates.

| | |
|---|---|
| Launch | `ros2 launch kai_bringup simulation.launch.xml world:=la_spezia.sdf` |
| Start point | `x:=10 y:=-372 yaw:=0.38` |
| Water | The port and the gulf, salt |
| Sea states | any; calm in the port |

The sea state sets the open gulf; a shelter map on the water scales the
waves down inside the breakwaters, so the port stays calm and the quays
calmer still (see
[What the competition sites share](#what-the-competition-sites-share)).

## Marina Bay

The venue of the Maritime RobotX Challenge 2026 (8 to 14 November 2026):
the Promontory at Marina Bay, Singapore, with the floating pontoon off its
east corner and the four courses, A to D, between the pontoon and the Marina
Boulevard seawall. Around it is the bay and the city out to 2.3 km: the
seawalls and bridges, more than 5000 buildings and 7000 trees from
OpenStreetMap, and the landmarks modeled on their own, Marina Bay Sands
and its SkyPark, the ArtScience Museum, the Esplanade's domes, the Singapore
Flyer (its wheel turns, once every 105 s), the Helix Bridge and the
Supertree Grove. The quays stand 3 m above the water, as measured at the
Promontory. The courses are placed from the organizers' site plan; the
event's pontoon and course elements are not in this world, so add your own,
or launch `robotx_2026.sdf` below, which has them.

The world's origin is the middle of the courses. The water is the Marina
Reservoir, fresh water behind the Marina Barrage, so buoyancy uses
1000 kg/m³, and there is no tide.

| | |
|---|---|
| Launch | `ros2 launch kai_bringup simulation.launch.xml world:=marina_bay.sdf` |
| Start points | course A `x:=-45 y:=12`, B `x:=-15 y:=-8`, C `x:=15 y:=-28`, D `x:=45 y:=-48`, each `yaw:=0.55` |
| Water | A freshwater reservoir in the city |
| Sea states | 0 to 2 |

The sky is a photographed one, Poly Haven's tropical looking cumulus with the
sun where the world's sun is, on a dome in the site model: Gazebo draws only
its built-in sky, whatever `<sky><cubemap_uri>` says. The water reflects the
same sky and the skyline around the bay.

`marina_bay_lite.sdf` is the day world's lite tier, with the
same venue, start points and collisions, but no trees, the ground and sky
at half size (182 MB of textures on the GPU against 388), no shadows, and
the animated water only out to 700 m from the bay's middle, the static
water plane past it. From the opening view it renders 15 to 19% faster on
the laptop's integrated GPU (53 against 45 frames per second at 1080p, 95
against 82 at 640 by 360), and 8 to 15% on the discrete one, where the
camera's copies bound the frame rate.

### RobotX 2026

```{figure} ../how-to/images/robotx-2026.jpg
:alt: The RobotX 2026 courses from above the Marina Boulevard seawall: buoy fields, delivery platforms and docks in front of the pontoon, its banners, canopies and flags, and the overcast bay behind

The RobotX 2026 world at its opening view, over courses A and B.
```

`robotx_2026.sdf` is Marina Bay set up as at the Maritime RobotX Challenge
2026, after the venue's photos and video. Each of the four courses, 30 m
wide and 36 m apart from 5 m off the Marina Boulevard seawall to 5 m off the
pontoon, has its boundary buoys (lettered A to D), the Task 1 buoy field,
the Task 2 buoys over the pipeline with a pinger under each, two delivery
platforms with a red, a green and a blue tin on each, and the docking bays.
The pontoon runs behind all four courses, from a few meters off the
Promontory to a gangway up to the promenade at the D end, with a dragon boat
berth on its bay side. Each course has its launch area there: the UAV launch
and landing platform and two USV launch fingers. Banners, canopies and flags
dress the pontoon, and the COURSE A to D tents stand on the promenade. The
day is overcast, as it was.

The elements are static, except the tins, which a UAV can pick up. They
come from the RobotX_2026 collection on Fuel, about 30 MB on first use.

| | |
|---|---|
| Launch | `ros2 launch kai_bringup simulation.launch.xml world:=robotx_2026.sdf` |
| Start points | the middle of each course's seawall end: course A `x:=-53 y:=0`, B `x:=-23 y:=-20`, C `x:=7 y:=-40`, D `x:=37 y:=-60`, each `yaw:=0.98` |
| Water | The Marina Reservoir, fresh, overcast |
| Sea states | 0 to 2 |

`robotx_2026.launch.py` adds the three vehicles a team brings, at the
pontoon of a course: a BlueBoat and a BlueROV2 Heavy afloat off the launch
fingers and an X500 on the UAV platform, with the sensors teams fielded in
2026. Needs [bluerobotics_models](https://github.com/HonuRobotics/bluerobotics_models)
and [holybro_models](https://github.com/HonuRobotics/holybro_models) in the
workspace.

```bash
ros2 launch kai_bringup robotx_2026.launch.py            # course:=a to d
```

| Vehicle | From its maker | Mounted as [accessories](../how-to/own-vehicle/accessories.md) |
|---|---|---|
| `blueboat` | IMU, compass, GPS at 5 Hz, Ping echosounder | A sensor tower on the crossbars with a 128 beam lidar on top, a stereo camera on its shelf and a case for the computers, and a hydrophone array |
| `bluerov2` | Camera, IMU, compass, depth (water pressure), DVL at 8 Hz | |
| `x500` | IMU, barometer, compass, GPS at 10 Hz, gimbal camera looking down | Rangefinder looking down |

Every sensor has noise except the BlueROV2's camera and the BlueBoat's Ping, and every topic is under its vehicle's name:
`ros2 topic list | grep blueboat`. The bridges publish reliably and only
what is subscribed to, so the simulation runs in real time until you ask
for the images: with every camera and lidar of the three vehicles
subscribed at once it runs at about half of it. The DVL's system costs
the most. It joins every render of the world, whether its topic is read
or not and whether a vehicle carries a DVL or not: in a copy of the world
without it, and with the DVL off the ROV, the same load runs at about three
quarters. That is why this is the only world that loads it.

## The aquatic center

An indoor pool: an Olympic competition pool, 50 by 25 m and 3 m deep, with ten
2.5 m lanes marked on its floor, and a diving well, 25 by 25 m and 5 m
deep, with a 6 by 6 m pit to 15 m against its west wall, under a platform
tower and four springboards. The hall around them has stands, a glazed
south wall the afternoon sun comes through, and a video board. There are no
lane ropes, so a vehicle has the pool's whole width.

| | |
|---|---|
| Launch | `ros2 launch kai_bringup simulation.launch.xml world:=aquatic_centre.sdf` |
| Start points | competition pool, lane 4 `x:=-20 y:=-1.25`; diving well, mid water `x:=45 z:=-2.5`; the pit `x:=36 z:=-12` |
| Water | A still pool, 3, 5 and 15 m deep |
| Sea states | 0 |

The world's origin is the middle of the water, x along the pools; lane 0
is the southern one, its center at y -11.25, and every lane is 2.5 m north
of the last. The hall lives on
[Gazebo Fuel](https://app.gazebosim.org/honurobotics/fuel/models/aquatic_centre):
the first launch downloads it, about 3 MB, and later ones use the cache.

- **It keeps the contract, indoors.** The world runs the systems every
  vehicle needs, so every launch file, spawn command and service works in
  it unchanged. The wind and the ocean current are still, and the wave
  source runs at sea state 0 with no water surface model: the pool's water
  is the hall model's own, and a drawn sea would run through the walls.
  Raising the sea state changes nothing you can see.
- **The water is salt.** A pool is fresh, but buoyancy uses 1025 kg/m³, as
  on the sea: the vehicles are trimmed for sea water, and in fresh water
  the neutral BlueROV2 would sink.
- **The water is a skin.** Gazebo draws no water volume, so seen from
  under the surface the walls and the floor take the water's color, but
  there is no haze.
- **Every collision is a box.** The pools' walls and floors, the deck, the
  stands, the tower, the springboards, the starting blocks and the hall's
  walls and roof all collide; the water, the glass, the flags and the
  fittings are drawn only.
- **Credits.** The hall is procedural, by Honu Robotics, CC BY 4.0; the sky
  outside the glass is Poly Haven's, CC0. Both are credited in
  `kai_gazebo/NOTICE`.
