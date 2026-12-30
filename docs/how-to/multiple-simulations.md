# Multiple simulations

Run separate simulations side by side on one computer, for example to compare two settings. Each needs a Gazebo partition and a ROS 2 domain of its own; otherwise a command sent to one reaches both. For several vehicles in one simulation, see [Multiple vehicles](several-vehicles.md).

## Start two simulations

Set both variables in a terminal before launching. In the first:

```bash
export GZ_PARTITION=sim_a ROS_DOMAIN_ID=1
ros2 launch kai_custom_vehicle sim.launch.xml
```

In the second:

```bash
export GZ_PARTITION=sim_b ROS_DOMAIN_ID=2
ros2 launch kai_custom_vehicle sim.launch.xml
```

- `GZ_PARTITION` separates the Gazebo topics and services. Any name works.
- `ROS_DOMAIN_ID` separates the ROS 2 topics. See [the ROS domain ID](https://docs.ros.org/en/lyrical/Concepts/Intermediate/About-Domain-ID.html) for the numbers to choose from.

The vehicles can keep the same name, since they never share a topic.

## Send a command to one of them

Every other terminal needs the variables of the simulation it works with, for `gz`, `ros2` and RViz alike. To set a current in the first only:

```bash
export GZ_PARTITION=sim_a ROS_DOMAIN_ID=1
gz topic -t /world/default/ocean_current/set -m gz.msgs.Param \
  -p 'params {key: "speed" value {type: DOUBLE double_value: 1.0}} params {key: "direction" value {type: DOUBLE double_value: 90}}'
```

The first boat drifts east, and the second stays where it is.

## With an autopilot

An autopilot talks to the simulation and the ground station over network ports, which these variables do not separate. Give each vehicle an instance number of its own as well, as in [ArduPilot with the launch](autopilot/ardupilot-launch.md).
