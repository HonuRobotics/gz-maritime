# Copyright 2026 Honu Robotics
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""
robotx_2026.launch.py agrees with the world and with the vehicle packages.

The launch writes down where each course's launch area is, numbers the
world has too, and its configs name parts and slots that live in
bluerobotics_models and holybro_models. Nothing else keeps the sides in
step. Here the vehicles start where the world puts the UAV platform and the
launch fingers of every course, and each instance, generated as the launch
generates it, carries the sensors and the mounts its configs ask for. No
simulation runs.

The vehicle packages have no rosdep keys, so a workspace without them skips
the generation and keeps the poses, which need this repository alone.
"""

import importlib.util
import math
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

from ament_index_python.packages import (get_package_prefix, get_package_share_directory,
                                         PackageNotFoundError)
import pytest

SHARE = Path(get_package_share_directory('kai_bringup'))
TOOL = Path(get_package_prefix('kai_bringup')) / 'lib' / 'kai_bringup' / 'instantiate_vehicle.py'
CONFIG = SHARE / 'config' / 'robotx_2026'

spec = importlib.util.spec_from_file_location(
    'robotx_2026_launch', SHARE / 'launch' / 'robotx_2026.launch.py')
launch_file = importlib.util.module_from_spec(spec)
spec.loader.exec_module(launch_file)

# How far off a launch finger's origin, along its heading, a vehicle floats.
OFF_THE_FINGER = 4.5
# The launch rounds the world's numbers to a millimetre and a milliradian.
NEAR = 2e-3

# What each instance has to carry: sensor topics under the vehicle's name,
# and the vehicle frame each accessory is mounted on.
EXPECTED = {
    'blueboat': (
        {'imu', 'mag', 'gps/fix', 'ping/range', 'lidar/scan', 'zed/left',
         'zed/right/image', 'hydrophones/pings'},
        {'tower': 'base_link', 'lidar': 'base_link', 'zed': 'base_link',
         'computers': 'base_link', 'hydrophones': 'base_link'}),
    'bluerov2': ({'imu', 'mag', 'pressure', 'camera/image', 'dvl/velocity'}, {}),
    'x500': (
        {'imu', 'mag', 'air_pressure', 'gps/fix', 'gimbal/image', 'rangefinder/range'},
        {'rangefinder': 'base_link'}),
}


def world_poses():
    """Return the pose (x, y, yaw) of every named include of the world."""
    world = Path(get_package_share_directory('kai_gazebo')) / 'worlds' / launch_file.WORLD
    poses = {}
    for include in ET.parse(world).getroot().iter('include'):
        name, pose = include.findtext('name'), include.findtext('pose')
        if name and pose:
            x, y, _, _, _, yaw = (float(v) for v in pose.split())
            poses[name] = (x, y, yaw)
    return poses


def start(vehicle, course):
    """Return where the launch puts a vehicle at a course: (x, y, yaw)."""
    x, y, _, yaw = launch_file.VEHICLES[vehicle][1]
    dx, dy = launch_file.COURSES[course]
    return x + dx, y + dy, yaw


def test_the_launch_knows_every_course_of_the_world():
    """A course added to the world, or taken from it, is one the launch has too."""
    in_world = {name.split('_')[0] for name in world_poses() if name.endswith('_uav_platform')}
    assert in_world == set(launch_file.COURSES)


@pytest.mark.parametrize('course', sorted(launch_file.COURSES))
def test_the_x500_starts_on_the_uav_platform(course):
    """At the platform's place and heading, in every course."""
    platform = world_poses()[f'{course}_uav_platform']
    assert start('x500', course) == pytest.approx(platform, abs=NEAR)


@pytest.mark.parametrize('course', sorted(launch_file.COURSES))
@pytest.mark.parametrize('vehicle, finger', (('blueboat', 0), ('bluerov2', 1)))
def test_the_boat_and_the_rov_float_off_their_launch_fingers(course, vehicle, finger):
    """Straight off the end of its finger, heading as the finger does."""
    fx, fy, fyaw = world_poses()[f'{course}_launch_finger_{finger}']
    x, y, yaw = start(vehicle, course)
    ahead = (x - fx) * math.cos(fyaw) + (y - fy) * math.sin(fyaw)
    aside = -(x - fx) * math.sin(fyaw) + (y - fy) * math.cos(fyaw)
    assert yaw == pytest.approx(fyaw, abs=NEAR)
    assert ahead == pytest.approx(OFF_THE_FINGER, abs=0.01)
    assert aside == pytest.approx(0, abs=0.01)


def missing_package(package):
    """Return why a package cannot be used, or None when it is there."""
    try:
        get_package_share_directory(package)
    except PackageNotFoundError as missing:
        return str(missing)
    return None


@pytest.mark.parametrize('vehicle', sorted(launch_file.VEHICLES))
def test_an_instance_carries_what_its_configs_ask_for(vehicle, tmp_path):
    """The parts, the slots and the mounts the configs name exist in the vehicle packages."""
    package, _, has_accessories = launch_file.VEHICLES[vehicle]
    missing = missing_package(package)
    if missing:
        pytest.skip(f'the instance needs its vehicle package: {missing}')
    generator = Path(get_package_prefix(package)) / 'lib' / package / 'configure_vehicle.py'
    out = subprocess.run(
        [str(TOOL), '--name', vehicle, '--out-dir', str(tmp_path),
         '--generator', f'{generator} --config {CONFIG / (vehicle + ".yaml")}',
         '--accessories', str(CONFIG / f'{vehicle}_accessories.yaml') if has_accessories else ''],
        capture_output=True, text=True, timeout=120)
    assert out.returncode == 0, out.stderr

    topics, mounts = EXPECTED[vehicle]
    assert bool(mounts) == has_accessories
    # With accessories the vehicle's own model is kept apart, in vehicle.sdf.
    files = (tmp_path / 'model.sdf', tmp_path / 'vehicle.sdf')
    models = [ET.parse(path).getroot() for path in files if path.is_file()]
    found = {sensor.findtext('topic') for model in models for sensor in model.iter('sensor')}
    assert {f'{vehicle}/{topic}' for topic in topics} <= found, \
        {f'{vehicle}/{topic}' for topic in topics} - found
    joints = {joint.findtext('child'): joint.findtext('parent')
              for joint in models[0].find('model').findall('joint')}
    assert {name: joints.get(name) for name in mounts} == mounts


def test_some_vehicles_are_taken_in_the_launch_order():
    """vehicles:= keeps the launch's order and refuses a vehicle it does not have."""
    assert launch_file.wanted_vehicles('x500, bluerov2') == ['bluerov2', 'x500']
    assert launch_file.wanted_vehicles(','.join(launch_file.VEHICLES)) == \
        list(launch_file.VEHICLES)
    for bad in ('', 'boat', 'bluerov2,boat'):
        with pytest.raises(ValueError, match='vehicles are some of'):
            launch_file.wanted_vehicles(bad)


def test_start_poses_are_read_and_bad_ones_refused():
    """poses:= gives four numbers per vehicle; anything else stops the launch."""
    assert launch_file.start_poses('') == {}
    assert launch_file.start_poses('bluerov2:-46.5,2.5,-4.5,0.2; x500:1,2,3,4') == {
        'bluerov2': (-46.5, 2.5, -4.5, 0.2), 'x500': (1.0, 2.0, 3.0, 4.0)}
    for bad in ('boat:1,2,3,4', 'x500:1,2,3', 'x500:1,2,3,a', 'x500',
                'blueboat:nan,inf,0,0', 'x500:1,2,-inf,0'):
        with pytest.raises(ValueError, match='poses are'):
            launch_file.start_poses(bad)


def spawns(**arguments):
    """Return {name: launch arguments} of the spawns robotx() makes with these arguments."""
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
    from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions

    def text(value):
        return perform_substitutions(context, normalize_to_list_of_substitutions(value))

    context = LaunchContext()
    # The launch's own defaults, then the arguments
    for action in launch_file.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            context.launch_configurations[action.name] = text(action.default_value)
    context.launch_configurations.update(arguments)
    found = {}
    for action in launch_file.robotx(context):
        if not isinstance(action, GroupAction):
            continue
        [include] = [a for a in action.get_sub_entities()
                     if isinstance(a, IncludeLaunchDescription)]
        args = {text(k): text(v) for k, v in include.launch_arguments}
        found[args['name']] = args
    return found


def test_the_launch_spawns_what_it_is_asked_for_where_it_is_asked(tmp_path):
    """vehicles:=, poses:= and config_dir:= reach the spawns; the others keep the pontoon."""
    missing = [m for m in (missing_package(p) for p, _, _ in launch_file.VEHICLES.values()) if m]
    if missing:
        pytest.skip(f'the spawns name the vehicle packages: {missing[0]}')
    every = spawns(gazebo_gui='false')
    assert sorted(every) == sorted(launch_file.VEHICLES)
    for name in ('bluerov2.yaml', 'x500.yaml', 'x500_accessories.yaml'):
        (tmp_path / name).write_text('{}')
    some = spawns(vehicles='bluerov2,x500', poses='bluerov2:-46.5,2.5,-4.5,0.2',
                  config_dir=f'{tmp_path}/')
    assert sorted(some) == ['bluerov2', 'x500']
    rov = some['bluerov2']
    assert (rov['x'], rov['y'], rov['z'], rov['yaw']) == ('-46.5', '2.5', '-4.5', '0.2')
    assert rov['generator'].endswith(f'--config {tmp_path}/bluerov2.yaml')
    assert some['x500']['accessories'] == f'{tmp_path}/x500_accessories.yaml'
    assert {k: some['x500'][k] for k in 'xyz'} == {k: every['x500'][k] for k in 'xyz'}


def test_a_config_dir_without_a_file(tmp_path):
    """A vehicle's missing config stops the launch, naming it; missing accessories are skipped."""
    (tmp_path / 'blueboat.yaml').write_text('{}')
    configs = launch_file.configs_in(str(tmp_path), ['blueboat'])
    assert configs == {'blueboat': (str(tmp_path / 'blueboat.yaml'), '')}
    with pytest.raises(ValueError, match='no x500.yaml'):
        launch_file.configs_in(str(tmp_path), ['blueboat', 'x500'])
