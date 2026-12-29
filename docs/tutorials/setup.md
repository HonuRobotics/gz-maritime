# Set up the workspace

The project is installed from source, with each of the project repositories in one colcon workspace. This page is the one description of that installation.

## Minimum requirements

The requirements are typically installed from binary packages following the ROS 2 instructions.

| You need | What for |
|---|---|
| Ubuntu 26.04 | The platform ROS 2 Lyrical targets. |
| [ROS 2 Lyrical](https://docs.ros.org/en/lyrical/), from binary packages | Launch files and the ROS side of every vehicle. |
| [Gazebo Jetty](https://gazebosim.org/docs/jetty), installed as ROS 2 Lyrical's `ros_gz` dependency (the default pairing) | The simulator. No separate Gazebo install is needed. |
| A GPU (recommended) | For the Gazebo GUI and camera-like sensors. Without one they are drawn on the CPU, typically more slowly. |

The environment underneath (for example a native Ubuntu install, a Docker container or a pixi environment) is deliberately not specified further for now.

One possible option for a portable, repeatable development environment is [drydock](#option-the-drydock-container), a container that provides the dependencies.

```{note}
These docs use `~/maritime_ws` as the workspace path, with the project's repositories in `src/`, and every command on every page is written against that layout. New users should follow the convention so that commands copy and paste as written. The location is a local decision: experienced users can put the workspace anywhere and substitute their own path.
```

## Create the workspace

```bash
mkdir -p ~/maritime_ws/src
```

If you plan to use the [autopilots](autopilot/index.md) and/or [drydock](https://github.com/HonuRobotics/drydock) project, also create a directory for their source within the workspace:

```bash
mkdir -p ~/maritime_ws/thirdparty
touch ~/maritime_ws/thirdparty/COLCON_IGNORE
```

## Clone the source repositories

```bash
cd ~/maritime_ws/src
git clone https://github.com/HonuRobotics/gz-maritime.git
git clone -b 0.0.4 https://github.com/HonuRobotics/ehukai.git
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

Run `rosdep` without `sudo`; it asks for the password itself when it needs to.

## Colcon Build

```bash
cd ~/maritime_ws
colcon build --merge-install
source install/setup.bash
```

The build should finish cleanly. There may be CMake deprecation warnings, which can be safely ignored.

Source `install/setup.bash` in every new terminal: besides ROS, it tells Gazebo where to find the worlds, models and plugins. See [Creating a workspace](https://docs.ros.org/en/lyrical/Tutorials/Beginner-Client-Libraries/Creating-A-Workspace/Creating-A-Workspace.html) in the ROS 2 tutorials for the basics of managing ROS 2 workspaces.

## Option: the drydock container

The [drydock](https://github.com/HonuRobotics/drydock) project provides one way to implement a development environment. Its `maritime` container includes the [minimum requirements](#minimum-requirements) and the build tools, and mounts your home directory at the same path, so the workspace above is used as it is.

On the host, after [Create the workspace](#create-the-workspace) and [Clone the source repositories](#clone-the-source-repositories):

```bash
cd ~/maritime_ws/thirdparty
git clone https://github.com/HonuRobotics/drydock.git
cd drydock
./drydock build maritime
./drydock run maritime
```

`run` opens a shell in the container. Carry on there from [Install the dependencies](#install-the-dependencies). For another shell, join the running container with `./drydock join maritime` (see `./drydock -h` for more options).

Next: [First simulation](first-simulation.md).
