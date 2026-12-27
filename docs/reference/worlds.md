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

| World | Site | Terrain | Water |
|---|---|---|---|
| `open_water.sdf` | Open sea, Monterey Bay coordinates | None; a landing pad at (8, -8); spawn anywhere | Open sea, any sea state |
| `sydney_regatta.sdf` | [Sydney International Regatta Centre](competition-sites.md#sydney-international-regatta-centre), VRX 2022 to 2024 | Built from open data | Rowing lake, fresh water |
| `benderson_park.sdf` | [Nathan Benderson Park](competition-sites.md#nathan-benderson-park), Sarasota, RobotX 2022 | Built from open data | Rowing lake, fresh water |
| `sand_island.sdf` | [Sand Island](competition-sites.md#sand-island), Honolulu, RobotX 2016 and 2018, VRX 2019 | Built from open data | Harbor channel and open ocean |
| `la_spezia.sdf` | [La Spezia](competition-sites.md#la-spezia), VORC 2020 | Built from open data | Port and gulf |
| `marina_bay.sdf` | [Marina Bay](competition-sites.md#marina-bay), Singapore, RobotX 2026 | Built from OpenStreetMap | Freshwater reservoir |
| `robotx_2026.sdf` | [Marina Bay set up for the Maritime RobotX Challenge 2026](competition-sites.md#robotx-2026) | `marina_bay.sdf`'s site with the four courses, their task elements and the dressed pontoon | Freshwater reservoir |
| `aquatic_centre.sdf` | [An indoor aquatic center](competition-sites.md#the-aquatic-center): an Olympic pool and a diving well with a 15 m pit | A hall | Still pool, no drawn sea |

Start points, sea states, download sizes, lite tiers and optional seabeds
are in [Competition sites and the pool](competition-sites.md).

Every world starts at sea state 1, Sand Island at 3 and the indoor pool
at 0, and takes any of the ten codes (the pool draws no sea), but each site's section says what fits it: a rowing lake never
sees more than wind chop (code 2 is 0.3 m waves), while the open water
world and the sea sites, Sand Island and La Spezia, take them all.
Change it with the
[wave service](services-and-topics.md#examples).

## The `open_water.sdf` world

World name: `default`.

| Element | Setting |
|---|---|
| Physics | DART, 4 ms step |
| `gz-sim-user-commands-system` | Spawning, moving and removing models |
| `gz-sim-scene-broadcaster-system` | Scene for the GUI |
| `gz-sim-sensors-system` | Rendered sensors (ogre2) |
| `gz-sim-imu-system`, `gz-sim-magnetometer-system`, `gz-sim-navsat-system`, `gz-sim-air-pressure-system` | IMU, magnetometer, GPS and barometer sensors |
| `gz-maritime-buoyancy-system` | Seawater 1025 kg/m³ below z = 0, air 1 kg/m³ above; `<enable_by_default>false</enable_by_default>`, no `<enable>` list |
| `gz-maritime-wind-system` | Still air by default (`<speed>0</speed>`) at a 10 m reference height, falling off toward the water with a 0.0002 m roughness length, changed at run time on the wind topic; pushes only marked collisions, with air at 1.225 kg/m³ and a drag coefficient of 1 unless a shape sets its own |
| `gz-maritime-ocean-current-system` | Slack water by default (`<speed>0</speed>`); a uniform, horizontal current set in the world file and changed at run time on the ocean current topic, kept on the world as a recipe any system can ask at a point and published as ground truth. A vehicle feels it through `gz-maritime-hydrodynamics-system`, or through collisions it marks, with seawater at 1025 kg/m³ and a drag coefficient of 1 unless a shape sets its own; gz-sim's own Hydrodynamics does not see it |
| `gz-sim-waves-fft-system` | Sea state 1, updated at 30 Hz; the waves travel toward +x (Gerstner alternative in the file, commented out) |
| `model://water_surface` | Draws the sea |
| `model://landing_pad` at (8, -8) | A static 4 m deck 1 m above the water, the only solid ground; spawn a quad on it at z = 1.25 |
| `<spherical_coordinates>` | 36.693509° N, 121.936568° W, elevation 0, ENU |
| `<gui>`: `OceanCurrentPanel`, `WindPanel`, `ScenarioPanel`, `AcousticsPanel` | The ocean current, wind, scenario and acoustics panels, docked on the right, drawing off, a wind sock on the landing pad's corner; see [Change and see the wind and the current](../tutorials/environment/wind-and-current.md) |
