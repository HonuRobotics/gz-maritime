# Gz Maritime

Maritime simulation of multi-domain vehicles for Gazebo and ROS 2.

```{figure} images/home.jpg
:alt: Seven labeled pictures from the simulator. The largest shows two BlueBoats, a BlueROV2 just below the surface and an X500 drone together at Marina Bay. Below it are a RobotX course with buoys, a BlueBoat on rough water, trails of wind and current over the sea, a BlueROV2 beside a shipwreck under water, an imaging sonar's fan, and a sidescan sonar image of the shipwreck

Vehicles at Marina Bay, and below them, scenes and sensor output from the worlds and tutorials in these docs.
```

The project provides general-purpose maritime simulation capabilites. It enables simulation af UxVs (USVs, UUVs, UAVs, UMVs etc), alone or together in authentic worlds, along with the capabilities to generate the environmental condistions: e.g, waves, wind, current and underwater visibility. The prjoect includs worlds, example vehicles, sensor plugins and the launch files that connect them to ROS 2.

The project is intended for:

- Developers of maritime autonomy, from university labs to companies, testing their software on a simulated vehicle, driven from ROS 2 or by an autopilot (ArduPilot or PX4).
- Developers with a vehicle of their own adding sensors, and running it in the provided worlds or in their own.
- Teams preparing for the Virtual RobotX (VRX) competition. The project also supports the specific platforms, sensors and tasks of VRX.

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
