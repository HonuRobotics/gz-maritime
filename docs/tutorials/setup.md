# Set up the workspace

The project is installed from source, with every repository in one colcon workspace. This page is the one description of that installation; every other page assumes it.

## Minimum requirements

Meeting these is up to you. They are installed from binary packages, following the ROS 2 instructions.

| You need | What for |
|---|---|
| Ubuntu 26.04 | The platform ROS 2 Lyrical targets. |
| [ROS 2 Lyrical](https://docs.ros.org/en/lyrical/), from binary packages | Launch files and the ROS side of every vehicle. |
| [Gazebo Jetty](https://gazebosim.org/docs/jetty), installed as ROS 2 Lyrical's `ros_gz` dependency (the default pairing) | The simulator. No separate Gazebo install is needed. |
| A GPU | For the Gazebo GUI and camera-like sensors. Physics and the IMU, GPS and magnetometer run without one. |

The environment underneath is deliberately not specified further for now. One option is [drydock](#option-the-drydock-container), a container that provides all of the above; a later version of this page may name one environment more exactly.

```{note}
These docs use `~/maritime_ws` as the workspace path, with `src/`, `tools/` and `thirdparty/` inside it, and every command on every page is written against that layout. New users should follow the convention so that commands copy and paste as written. The location is a local decision: experienced users can put the workspace anywhere and substitute their own path.
```

## Create the workspace

```bash
mkdir -p ~/maritime_ws/src
mkdir -p ~/maritime_ws/tools
mkdir -p ~/maritime_ws/thirdparty
touch ~/maritime_ws/tools/COLCON_IGNORE
touch ~/maritime_ws/thirdparty/COLCON_IGNORE
```

## Clone the source

```bash
cd ~/maritime_ws/src
git clone https://github.com/HonuRobotics/gz-maritime.git
git clone https://github.com/HonuRobotics/ehukai.git
git clone https://github.com/HonuRobotics/bluerobotics_models.git
git clone https://github.com/HonuRobotics/holybro_models.git
```

[Ehukai](https://github.com/HonuRobotics/ehukai), the spectral wave library, is a plain CMake package. In the same workspace, colcon builds it before the wave package that needs it, so there is no separate install step.

## Install the dependencies

In a shell with ROS 2 sourced:

```bash
cd ~/maritime_ws
rosdep update
rosdep install --from-paths src --ignore-src -y
```

Run `rosdep` without `sudo`; it asks for the password itself when it needs to. Everything else the build needs (`xacro`, `robot_state_publisher`, the message packages) is installed by this step.

## Build

```bash
cd ~/maritime_ws
colcon build --merge-install
source install/setup.bash
```

The build should finish cleanly. There may be CMake deprecation warnings, which can be ignored.

The project standard is `colcon build --merge-install`. Source `install/setup.bash` in every new terminal: besides ROS, it tells Gazebo where to find the worlds, models and plugins.

The build generates the default vehicle artifacts from each vehicle's config (the URDF, the composed Gazebo model, the ros_gz bridge config); see [Design](https://honurobotics.github.io/bluerobotics_models/lyrical/design/architecture.html) for what is generated where.

## Check

```bash
ros2 pkg list | grep -E "kai_|gz_buoyancy|gz_thruster"
```

You should see `gz_buoyancy`, `gz_thruster`, `kai_bringup`, `kai_custom_vehicle` and `kai_gazebo`.

## Option: the drydock container

[drydock](https://github.com/HonuRobotics/drydock) is one way to meet the minimum requirements without installing ROS 2 and Gazebo on your machine. Its `maritime` container has Ubuntu, ROS 2, Gazebo and the build tools, and mounts your home directory at the same path, so the workspace above is used as it is.

On the host, after [Create the workspace](#create-the-workspace) and [Clone the source](#clone-the-source):

```bash
cd ~/maritime_ws/tools
git clone https://github.com/HonuRobotics/drydock.git
cd drydock
./drydock build maritime
./drydock run maritime
```

`run` opens a shell in the container. Carry on there from [Install the dependencies](#install-the-dependencies). For another shell, join the running container with `./drydock join maritime` (see `./drydock -h` for more options).

Next: [First simulation](first-simulation.md).
