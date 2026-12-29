# Gz Maritime

Maritime simulation of multi-domain vehicles for Gazebo and ROS 2

```{figure} images/home.jpg
:alt: Three BlueBoats riding the swell of the gulf of La Spezia, the city and its hills behind

Three BlueBoats riding the waves in the gulf of La Spezia, at sea state 3.
```

What you get: % CLAUDE: Revise this from what gz-maritime "is" at a high level and weave in the user cases (intended users)

- **An ocean.** Two wave models, a fast analytic one and a high-fidelity spectral one, driven by a single "sea state" setting you can change while the simulation runs.
- **An open water world** with seawater buoyancy and the systems that IMU, GPS and magnetometer sensors need.
- **Your own vehicles.** A vehicle marks which of its shapes float, so the world never has to know about it in advance, and several can share one simulation. A small example boat shows every step.
- **ROS 2 bring-up.** One launch file starts Gazebo, and one puts any vehicle on it, as many times as you like, with its topics bridged to ROS 2.

% CLAUDE: Note that the project is a general-purpose maritime simulation project, but also supports the specific platforms, sensors and tasks of VRX

## Where to start

- **Try the simulator.** [Tutorials](tutorials/index.md) takes you from a fresh machine to driving a boat on the ocean.
- **VRX 2027.** [Competitions](competitions/index.md) is where teams preparing for the Virtual RobotX competition begin.
- **Explanation.** The [Explanation](explanation/index.md) pages cover the models behind the ocean, the vehicles and the sensors, and their limits.

## About these docs

The four main sections are the four kinds of documentation in [Diátaxis](https://diataxis.fr/): learning, goals, understanding and information. Use the sidebar to browse; nothing has to be read in order except the sequences marked "in order".

| Section | What is in it |
|---|---|
| [Tutorials](tutorials/index.md): learning | End to end: setup and a first simulation, then sensors, the conditions, worlds and fleets, and autopilots. |
| [How-to guides](how-to/index.md): goals | One task or feature each, for adapting the simulator to your own vehicle, world or code. |
| [Explanation](explanation/index.md): understanding | The models behind the simulation, why they are built this way, and their limits. |
| [Reference](reference/index.md): information | Launch files, worlds, plugin parameters, services, topics, vehicles. |
| [Design](design/index.md) | The design documents the code is built against, for contributors. |
| [Competitions](competitions/index.md) | VRX 2027. |

The BlueBoat and BlueROV2 are documented in [bluerobotics_models](https://honurobotics.github.io/bluerobotics_models/lyrical/index.html), and the Holybro X500 in [holybro_models](https://honurobotics.github.io/holybro_models/lyrical/index.html). Setup, tutorials and anything that applies to every vehicle are here.

These packages target **ROS 2 Lyrical** and **Gazebo Jetty** on Ubuntu 26.04.

```{toctree}
:hidden:
:maxdepth: 4

Home <self>
Tutorials: learning <tutorials/index>
How-to guides: goals <how-to/index>
Explanation: understanding <explanation/index>
Reference: information <reference/index>
Design <design/index>
Competitions <competitions/index>
```

```{toctree}
:hidden:
:caption: Companion docs

bluerobotics_models <https://honurobotics.github.io/bluerobotics_models/lyrical/>
holybro_models <https://honurobotics.github.io/holybro_models/lyrical/>
```
