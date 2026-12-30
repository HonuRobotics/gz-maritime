# ArduPilot with the launch

Fly the X500 under ArduCopter in the simulation the launch starts, with
its ROS 2 bridge; then two of them, and one beside a PX4 one.

## Prerequisites

[Fly the X500 with ArduPilot](../../tutorials/autopilot/x500-ardupilot.md).

## With the launch

In a shell with the workspace and the ArduPilot environment:

```bash
ros2 launch x500_gazebo sim.launch.xml ardupilot:=true
```

It spawns the ArduPilot variant of the model, named `x500`, with the ROS 2
topics of any X500. One of them does nothing here:
`/x500/command/motor_speed` is bridged, but in this variant the motors
listen to ArduPilot alone. Then, in a second shell:

```bash
ros2 run x500_gazebo ardupilot_sitl.py --console --map
```

and fly it as in the first flight, or with
[`ardupilot_mission.py`](../../tutorials/autopilot/mission-x500-ardupilot.md).

With the option the launch takes another world by itself,
`worlds/x500_ground_1ms.sdf`: the ground of `x500_ground.sdf`, stepping at
1 ms. Give `world:=` a world of your own and it must step at 1 ms too.

## Several vehicles

Every vehicle needs three things of its own: a **name**, a model generated
for it, and an ArduPilot **instance** number, from 0.

With the first quad flying as above, a second, `uav_b`, 3 m to its left:

```bash
ros2 run x500_gazebo configure_vehicle.py \
  --config $(ros2 pkg prefix --share x500_description)/config/x500.yaml \
  --name uav_b --ardupilot --instance 1 --out-dir $HOME/uav_b
ros2 run ros_gz_sim create -name uav_b -file $HOME/uav_b/model.sdf -y 3 -z 0.25
```

and its ArduPilot, in a shell of its own:

```bash
ros2 run x500_gazebo ardupilot_sitl.py --instance 1 --console --map
```

Start it once the first is flying. `ardupilot_sitl.py` builds ArduCopter if
it needs to, and two that start at the same moment build in the same folder:
one of them fails and leaves the build half done. A script that starts
several can add `-N`, which goes on to `sim_vehicle.py` and skips the build.

| | `x500`, instance 0 | `uav_b`, instance 1 |
|---|---|---|
| Motor channels | `/x500/rotor_<n>/cmd` | `/uav_b/rotor_<n>/cmd` |
| Gazebo to ArduPilot | UDP 9002 | UDP 9012 |
| MAVLink, to MAVProxy or a script | TCP 5760 | TCP 5770 |
| MAVLink, second port | TCP 5762 | TCP 5772 |

`ardupilot_mission.py --instance 1` addresses the second. Both were flown
here at once, at real time: one around the square, the other up to 4 m and
down.

## One of each autopilot

An X500 under PX4 beside one under ArduCopter, in one world. The ArduPilot
one from the launch, 6 m to the right:

```bash
ros2 launch x500_gazebo sim.launch.xml ardupilot:=true y:=-6
ros2 run x500_gazebo ardupilot_sitl.py --console --map      # second shell
```

The PX4 one generated for that world, in a shell with the PX4 environment:

```bash
world=$(ros2 pkg prefix --share x500_gazebo)/worlds/x500_ground_1ms.sdf
ros2 run x500_gazebo configure_vehicle.py \
  --config $(ros2 pkg prefix --share x500_description)/config/x500.yaml \
  --name uav_p --px4 --world $world --out-dir $HOME/uav_p
ros2 run ros_gz_sim create -name uav_p -file $HOME/uav_p/model.sdf -z 0.25
ros2 run x500_gazebo px4_sitl.py --world x500_ground_1ms --name uav_p
```

Flown here at once: the PX4 one around the square with `px4_mission.py`,
the ArduPilot one up to 4 m and down beside it.

## Things to know

- **A 4 ms world does not work.** ArduCopter runs its loop at 400 Hz on a
  1000 Hz IMU; in `x500_ground.sdf` it refuses to arm, with
  `PreArm: Main loop slow (250Hz < 400Hz)`.
- **Each model needs an instance number of its own**: two models with one
  number wait on one port, for one ArduPilot.
- **A second quad spawned as above has no ROS bridge of its own**: the
  launch bridges the first. For a bridge and `robot_state_publisher` per
  vehicle, spawn them as [Multiple vehicles](../several-vehicles.md#a-second-instance-in-the-same-world)
  describes, in a world that steps at 1 ms, adding
  `--ardupilot --instance <n>` to the generator command.
- **The same mission for two vehicles is the same place for two
  vehicles.** A plan's positions are on the Earth, not from where each
  quad stands: give each its own plan.
- **The ground station port.** The first ArduPilot's MAVProxy and PX4 both
  send to QGroundControl on UDP 14550 unless told otherwise. Flying one of
  each at once, give one of them another port. A second ArduPilot,
  instance 1, sends to 14560.
