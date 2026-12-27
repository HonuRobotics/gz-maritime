# Set up ArduPilot SITL

Install ArduPilot software in the loop (SITL) and its Gazebo plugin, so a vehicle in these models can be driven by the same autopilot firmware it runs on the water.

ArduPilot is optional: it is not necessary to simulate many robots. It is the default for many low-level control and navigation solutions, so the integration here is a reference implementation.

This page has only been tested using [drydock](https://github.com/HonuRobotics/drydock)'s `maritime` container.

## Prerequisites

[Set up the workspace](../../tutorials/setup.md).

## What gets installed

Four pieces, which stay separate:

| Piece | What it is | How it is installed | Where it goes |
|---|---|---|---|
| ArduPilot firmware | the real flight code compiled for x86 — `ardurover`, plus `sim_vehicle.py` | source, built with `waf` | `~/maritime_ws/thirdparty/ardupilot` |
| `ardupilot_gazebo` | a Gazebo system plugin that speaks ArduPilot's UDP protocol and drives model joints | source, built with `cmake` | `~/maritime_ws/thirdparty/ardupilot_gazebo` |
| MAVProxy | command-line ground station; comes up with `sim_vehicle.py` | pip | the ArduPilot venv |
| QGroundControl | GUI ground station, what a BlueBoat operator uses | AppImage download | anywhere; not needed for the smoke test |

## Clone the sources

Both checkouts below are pinned: ArduPilot to the `Rover-4.7.1` release tag, and the `ardupilot_gazebo` clone is fixed by commit hash.

```bash
mkdir -p ~/maritime_ws/thirdparty
cd ~/maritime_ws/thirdparty
git clone https://github.com/ArduPilot/ardupilot.git
git -C ardupilot checkout Rover-4.7.1
git -C ardupilot submodule update --init --recursive

git clone https://github.com/ArduPilot/ardupilot_gazebo.git
git -C ardupilot_gazebo checkout 082a0fe231f6e63bc8d1598f1cba461d9e2ea7f5
```

## Build the Gazebo plugin

Install the GStreamer development packages. The plugin requires them unconditionally, even though only the camera plugin uses them.

```bash
sudo apt install libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev
```

In a shell with the workspace sourced:

```bash
cd ~/maritime_ws/thirdparty/ardupilot_gazebo

export GZ_VERSION=jetty
cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build -j$(nproc)
```

`GZ_VERSION=jetty` is not optional. With the variable unset, `ardupilot_gazebo`'s CMakeLists falls through to its Harmonic branch and looks for `gz-sim8`.

The resulting shared libraries are in `build/`, e.g.,  `libArduPilotPlugin.so`.

## Build the ArduPilot firmware

In the same shell:

```bash
cd ~/maritime_ws/thirdparty/ardupilot
python3 -m venv --system-site-packages venv-ardupilot

DO_PYTHON_VENV_ENV=0 Tools/environment_install/install-prereqs-ubuntu.sh

source venv-ardupilot/bin/activate
pip install MAVProxy future
./waf configure --board sitl
./waf rover
./waf sub
./waf copter
```

On Ubuntu 26.04 the installer of this ArduPilot release stops with an error before it installs any Python package, which is why `pip install` follows it. The drydock container already has the system packages the build needs.

ArduPilot's prerequisites installer, `install-prereqs-ubuntu.sh`, asks before each step. Answer yes to the package installs, and `N` when it offers to add `Tools/autotest` to `PATH` in your shell login file. `DO_PYTHON_VENV_ENV=0` already stops its other login edit, activating the venv in every terminal. Both edits would go to the host's `~/.profile` through the bind mount; the environment script below handles both instead.

```{warning}
For drydock: `$HOME` is bind-mounted into the drydock container at the same path, so
anything the prereq installer writes to your home directory appears on the host
too. That is why it runs without `-y`: `-y` answers yes to its shell-login
prompts as well, appending a venv activation and a `PATH` line to your
`~/.profile`, so every *host* terminal would then try to activate a venv built
against the container's Python.
```

Building `rover` alone is enough for the BlueBoat, and `sub` for the BlueROV2. `./waf copter` as well if you want the Iris smoke test below.

The reason for the venv is in [Autopilots in the loop](../../explanation/autopilots.md#why-ardupilots-python-packages-go-in-a-venv).

### Verify the Python environment (optional)

If the Python packages are missing, the symptom shows up later: `sim_vehicle.py` stops at `Run MavProxy` with `No such file or directory: 'mavproxy.py'`. If you see that, or want to check now, run this in the venv — every `pip install` on this page goes there, never into the system Python:

```bash
source ~/maritime_ws/thirdparty/ardupilot/venv-ardupilot/bin/activate
for m in future pymavlink serial MAVProxy em pexpect lxml numpy psutil yaml; do
  python3 -c "import $m" 2>/dev/null || echo "MISSING $m"
done
```

Expect no output. If you see any of them missing (`future`, `pymavlink`, `serial` are `MAVProxy`) then fix by direct pip install.

```bash
pip install MAVProxy future
```


## Environment

SITL needs the Gazebo variables, `Tools/autotest` on `PATH` and the ArduPilot venv. They go in one script rather than a login file, because `$HOME` is shared with the host. Write the file once:
```bash
cat > ~/maritime_ws/thirdparty/setup-ardupilot.sh <<'EOF'
# Source before running gz sim or sim_vehicle.py.
AP=$HOME/maritime_ws/thirdparty/ardupilot
AP_GZ=$HOME/maritime_ws/thirdparty/ardupilot_gazebo
export ARDUPILOT_DIR=$AP

# Activate the venv FIRST. Sourcing activate restores PATH to its pre-venv
# value, so anything added before it is silently discarded.
[ "$VIRTUAL_ENV" = "$AP/venv-ardupilot" ] || . "$AP/venv-ardupilot/bin/activate"

export GZ_VERSION=jetty
export GZ_SIM_SYSTEM_PLUGIN_PATH=$AP_GZ/build${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}
export GZ_SIM_RESOURCE_PATH=$AP_GZ/models:$AP_GZ/worlds${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}
export SDF_PATH=$GZ_SIM_RESOURCE_PATH

case ":$PATH:" in
  *":$AP/Tools/autotest:"*) ;;
  *) export PATH="$AP/Tools/autotest:$PATH" ;;
esac
EOF
```

Then source it in every shell doing SITL work, after the colcon workspace, since it appends to paths the workspace has already set:

```bash
source ~/maritime_ws/thirdparty/setup-ardupilot.sh
```

`ARDUPILOT_DIR` is where holybro_models' tools look for ArduPilot.

## Smoke test - Iris UAV


Two shells. In the first:

```bash
source ~/maritime_ws/thirdparty/setup-ardupilot.sh
gz sim -v4 -r iris_runway.sdf
```

You should see the Iris UAV on a runway:

```{figure} ../../tutorials/images/iris_gazebo.png
:alt: The Iris quadcopter standing on a runway in the Gazebo viewport

The `iris_runway` world with the Iris model loaded, before SITL connects. The
vehicle sits inert at this point: the plugin is listening on UDP 9002 and
nothing is commanding it.
```

In a second terminal:

```bash
source ~/maritime_ws/thirdparty/setup-ardupilot.sh
AP=$HOME/maritime_ws/thirdparty/ardupilot/Tools/autotest/default_params
sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --console --map -w \
  --add-param-file=$AP/copter.parm \
  --add-param-file=$AP/gazebo-iris.parm
```

The two `--add-param-file` arguments layer the frame's parameter files on top of whatever `sim_vehicle.py` loads for `-f gazebo-iris` model.

If it stops at `Run MavProxy` with `No such file or directory: 'mavproxy.py'`, the venv is missing MAVProxy: see [Verify the Python environment](#verify-the-python-environment-optional).

Then at the MAVProxy prompt (the terminal in which you ran `sim_vehicle.py`):

```
mode guided
arm throttle
takeoff 5
```

The quadcopter should lift off in the Gazebo window and hold five meters.

```{figure} ../../tutorials/images/iris_takeoff.png
:alt: The Iris quadcopter hovering above the runway, with the MAVProxy console and map alongside

The Iris holding altitude under ArduCopter.  The
firmware (ardu), the gazebo plugin and the ground station(mavproxy) are all talking on the standard example
```

Next, one of: [Drive the BlueBoat with ArduRover](../../tutorials/autopilot/blueboat-ardurover.md), [Dive the BlueROV2 with ArduSub](../../tutorials/autopilot/bluerov2-ardusub.md) or [Fly the X500 with ArduPilot](../../tutorials/autopilot/x500-ardupilot.md).

## Troubleshooting

**`Could NOT find gz-sim8`** — `GZ_VERSION` is unset or not `jetty`. See above.

**`gstreamer-1.0` not found at configure time** — the GStreamer development packages are missing: install them as in [Build the Gazebo plugin](#build-the-gazebo-plugin).

**`[Errno 2] No such file or directory: 'mavproxy.py'`**, or **`ModuleNotFoundError: No module named 'future'`** from `rline.py` — the Python packages are missing. Run the verification above.

**`sim_vehicle.py: command not found`** — `setup-ardupilot.sh` has not been sourced in this shell. The prereq script only adds `Tools/autotest` to `PATH` if you accept its prompt, which under drydock you should not.

**`you need to install pexpect with 'python3 -m pip install pexpect'`** — the prereq script has not been run, or its venv is not active. If `venv-ardupilot` does not exist in the ArduPilot checkout, create it and run the script as in [Build the ArduPilot firmware](#build-the-ardupilot-firmware). Otherwise `source ~/maritime_ws/thirdparty/ardupilot/venv-ardupilot/bin/activate` and try again. Resist the suggestion in the message: a system-wide pip install is refused on Ubuntu 26.04, and forcing it past that puts ArduPilot's pinned dependencies alongside ROS's.

**Gazebo starts but the vehicle never arms, and MAVProxy reports no heartbeat from the physics backend** — the two processes are not talking. SITL sends to UDP 9002 and the plugin listens there; check that the model's `<fdm_addr>` is `127.0.0.1` and that both are running inside the same container.

**`PreArm: Motors: Check frame class and type`** — the frame's parameters were never applied. Either the checkout is not at the pin (`git -C ~/maritime_ws/thirdparty/ardupilot tag --points-at HEAD` should list `Rover-4.7.1`; newer ArduPilot does not load frame defaults when `--model` is given) or the `--add-param-file` arguments were dropped. Keep both arguments; `-w` alone does not help, because there are no defaults for it to reload.

**The vehicle arms but does not move** — usually the frame argument. The frame passed to `sim_vehicle.py` has to match the model's `<control>` channel wiring, and `--model JSON` has to be present or SITL uses its own internal physics and ignores Gazebo entirely.

**The vehicle arms, the thruster topics carry commands, and still nothing moves** — the thruster plugin is not loaded. Check that `GZ_SIM_SYSTEM_PLUGIN_PATH` still contains the workspace's `install/lib` after sourcing this script; if it holds only `ardupilot_gazebo/build`, the script is overwriting it rather than appending, and `gz-maritime-thruster-system` cannot be found. Commands keep flowing because `ArduPilotPlugin` publishes them regardless of whether anything is listening.

**`[warning] [ArduPilotPlugin.cc] ArduPilot controller has reset`**, once at startup and then roughly once a minute — expected, and not a problem with your setup. It is an upstream bug in `ardupilot_gazebo`: the plugin keeps ArduPilot's 32-bit frame counter in a `uint16_t`, so the counter wraps about every 66 seconds at 1000 Hz and the plugin reads the wrap as SITL having restarted. The startup one has a different cause, an initial frame count of -1, and is equally harmless. The fix is a one-word change to the variable's type, open upstream as [ardupilot_gazebo#174](https://github.com/ArduPilot/ardupilot_gazebo/pull/174); nothing in the simulation is reset when the message appears.
