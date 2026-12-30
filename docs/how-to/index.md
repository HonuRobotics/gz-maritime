# How-to guides

How-to guides each address one task or feature, for a reader who already has a simulation running ([Tutorials](../tutorials/index.md)) and is adapting it to their own vehicle, world or code.

- [Bring your own vehicle](own-vehicle/index.md): put a vehicle on the ocean, from its description to floating, thrusters and sensors. Follow these in order.
- [Bring your own world](own-world.md): run the simulation in a world file of your own.
- [Customize sensing](sensors/index.md): sonar, acoustic pingers, and cameras under water and in weather.
- [Multiple vehicles](several-vehicles.md): copies of a vehicle, or different vehicles, in one world.
- [Multiple simulations](multiple-simulations.md): separate simulations side by side on one computer.
- [Publish cameras and lidars without the bridge](sensor-transport.md): the cameras and lidars in ROS 2 through gz_sensors_rosidl_buffer, in CPU or GPU memory.
- [Autopilots](autopilot/index.md): install ArduPilot or PX4, and run ArduPilot from the launch.
- [Troubleshooting](troubleshooting.md): fixes for common failures.

```{toctree}
:hidden:
:maxdepth: 2

own-vehicle/index
own-world
sensors/index
several-vehicles
multiple-simulations
sensor-transport
autopilot/index
troubleshooting
```
