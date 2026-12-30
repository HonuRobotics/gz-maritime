# Worlds

These worlds share one contract: the systems every vehicle needs, the
gz-maritime buoyancy reading marked collisions, the waterline at z = 0 and
the wave field for the drawn sea. Pass any of them to the simulation launch
as `world:=<name>.sdf`; the spawn launch then puts vehicles into it by name.
Four of them are venues of the Virtual RobotX competition (VRX) and the
Virtual Ocean Robotics Challenge (VORC), two are the venue of the
Maritime RobotX Challenge 2026, plain and set up for it; the last is an indoor pool.
All of them are named `default` inside, so the [services](services-and-topics.md) work on
every one.

````{list-table}
:header-rows: 1
:widths: 30 70
:width: 100%

* - View
  - World
* - ```{image} ../tutorials/images/open-water.jpg
    :alt: The open sea to the horizon
    :width: 240px
    ```
  - **`open_water.sdf`**

    Monterey Bay coordinates\
    Open sea, any sea state\
    No terrain, a landing pad at (8, -8), spawn anywhere
* - ```{image} ../how-to/images/sydney-regatta.jpg
    :alt: A rowing lake with eucalypts on its banks and mountains on the horizon
    :width: 240px
    ```
  - **`sydney_regatta.sdf`**

    [Sydney International Regatta Centre](competition-sites.md#sydney-international-regatta-centre), VRX 2022 to 2024\
    Rowing lake, fresh water\
    Terrain built from open data
* - ```{image} ../how-to/images/benderson-park.jpg
    :alt: The rowing lake at Nathan Benderson Park
    :width: 240px
    ```
  - **`benderson_park.sdf`**

    [Nathan Benderson Park](competition-sites.md#nathan-benderson-park), Sarasota, RobotX 2022\
    Rowing lake, fresh water\
    Terrain built from open data
* - ```{image} ../how-to/images/sand-island.jpg
    :alt: Honolulu harbor, with container cranes along the quay
    :width: 240px
    ```
  - **`sand_island.sdf`**

    [Sand Island](competition-sites.md#sand-island), Honolulu, RobotX 2016 and 2018, VRX 2019\
    Harbor channel and open ocean\
    Terrain built from open data
* - ```{image} ../how-to/images/la-spezia.jpg
    :alt: The port of La Spezia
    :width: 240px
    ```
  - **`la_spezia.sdf`**

    [La Spezia](competition-sites.md#la-spezia), VORC 2020\
    Port and gulf\
    Terrain built from open data
* - ```{image} ../how-to/images/marina-bay.jpg
    :alt: Marina Bay, with Marina Bay Sands across the water
    :width: 240px
    ```
  - **`marina_bay.sdf`**

    [Marina Bay](competition-sites.md#marina-bay), Singapore, RobotX 2026\
    Freshwater reservoir\
    Terrain built from OpenStreetMap
* - ```{image} ../how-to/images/robotx-2026.jpg
    :alt: Marina Bay with the RobotX 2026 courses
    :width: 240px
    ```
  - **`robotx_2026.sdf`**

    [Marina Bay set up for the Maritime RobotX Challenge 2026](competition-sites.md#robotx-2026)\
    Freshwater reservoir\
    `marina_bay.sdf` with the four courses, their task elements and the dressed pontoon
* - ```{image} ../how-to/images/aquatic-centre.jpg
    :alt: An indoor competition pool with the diving well beyond
    :width: 240px
    ```
  - **`aquatic_centre.sdf`**

    [An indoor aquatic center](competition-sites.md#the-aquatic-center)\
    An Olympic pool and a diving well with a 15 m pit, in a hall\
    Still water, no drawn sea
````

This list is not guaranteed to be complete. To see every world, look in the source: each world is an SDF file in a package's `worlds/` folder, and the comment at its top says what it is.

- [`kai_gazebo/worlds`](https://github.com/HonuRobotics/gz-maritime/tree/lyrical/kai_gazebo/worlds): the worlds above, their lite tiers, and the acoustic and underwater camera demos.
- [`gz_sonar/worlds`](https://github.com/HonuRobotics/gz-maritime/tree/lyrical/gz_sonar/worlds): the sonar scenes.
- [`blueboat_gazebo/worlds`](https://github.com/HonuRobotics/bluerobotics_models/tree/lyrical/blueboat_gazebo/worlds), [`bluerov2_gazebo/worlds`](https://github.com/HonuRobotics/bluerobotics_models/tree/lyrical/bluerov2_gazebo/worlds) and [`x500_gazebo/worlds`](https://github.com/HonuRobotics/holybro_models/tree/lyrical/x500_gazebo/worlds): worlds for one vehicle.

Start points, sea states, download sizes, lite tiers and optional seabeds
are in [Competition sites and the pool](competition-sites.md).

Every world starts at sea state 1, Sand Island at 3 and the indoor pool
at 0, and takes any of the ten codes (the pool draws no sea), but each site's section says what fits it: a rowing lake never
sees more than wind chop (code 2 is 0.3 m waves), while the open water
world and the sea sites, Sand Island and La Spezia, take them all.
Change it with the
[wave service](services-and-topics.md#examples).
