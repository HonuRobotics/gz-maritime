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
The RobotX 2026 course with the three vehicles a team brings, at a pontoon.

A BlueBoat and a BlueROV2 Heavy in the water beside the pontoon of a course
and an X500 on its UAV platform, each with the sensors teams fielded in
2026: what the vehicle carries from its maker comes from its own package
and config (config/robotx_2026/<vehicle>.yaml); what a team bolts on, the
lidar, the stereo camera and the hydrophones of the boat and the
rangefinder of the X500, is mounted from config/robotx_2026/
<vehicle>_accessories.yaml. Needs bluerobotics_models and holybro_models
built in the workspace.

    ros2 launch kai_bringup robotx_2026.launch.py
    ros2 launch kai_bringup robotx_2026.launch.py course:=c gazebo_gui:=false

vehicles:= takes some of them, poses:= starts them elsewhere, config_dir:=
reads their configs from another directory and world:= runs another file
of the course, for measurements. sensor_transport:=cpu or gpu publishes the
cameras and lidars with gz_sensors_rosidl_buffer instead of ros_gz_bridge;
cameras:= and camera_plugins:= change every camera, for measurements too:

    ros2 launch kai_bringup robotx_2026.launch.py vehicles:=bluerov2 \
        poses:='bluerov2:-46.5,2.5,-4.5,0.2'
"""

import math
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare

WORLD = 'robotx_2026.sdf'

# Where each course's pontoon is, as an offset from course a's (x, y): the
# courses are copies of one another across the reservoir.
COURSES = {
    'a': (0.0, 0.0),
    'b': (30.035, -20.036),
    'c': (59.987, -40.016),
    'd': (90.022, -60.051),
}

# Each vehicle: its generator package, where it starts at course a's pontoon
# (x, y, z, yaw) and whether it carries accessories. The boat and the ROV
# float off the launch fingers, heading as the pontoon does; the X500 stands
# on the UAV platform.
VEHICLES = {
    'blueboat': ('blueboat_gazebo', (-40.545, 34.019, 0.05, -2.159), True),
    'bluerov2': ('bluerov2_gazebo', (-38.049, 32.354, -0.3, -2.159), False),
    'x500': ('x500_gazebo', (-41.680, 38.624, 0.55, -0.588), True),
}


def wanted_vehicles(text):
    """Return the vehicles of a comma separated list, in VEHICLES' order; refuse others."""
    wanted = [v.strip() for v in text.split(',') if v.strip()]
    unknown = [v for v in wanted if v not in VEHICLES]
    if unknown or not wanted:
        raise ValueError(f'vehicles are some of {sorted(VEHICLES)}, not {text!r}')
    return [v for v in VEHICLES if v in wanted]


def start_poses(text):
    """Return {vehicle: (x, y, z, yaw)} from '<vehicle>:<x>,<y>,<z>,<yaw>;...', finite numbers."""
    poses = {}
    for item in filter(None, (i.strip() for i in text.split(';'))):
        vehicle, _, values = item.partition(':')
        try:
            numbers = tuple(float(v) for v in values.split(','))
        except ValueError:
            numbers = ()
        if vehicle not in VEHICLES or len(numbers) != 4 or \
                not all(math.isfinite(n) for n in numbers):
            raise ValueError(f'poses are <vehicle>:<x>,<y>,<z>,<yaw>;..., not {item!r}')
        poses[vehicle] = numbers
    return poses


def configs_in(config_dir, wanted):
    """
    Return {vehicle: (its config, its accessories or '')} from a directory.

    A vehicle without its <vehicle>.yaml stops the launch; one without its
    <vehicle>_accessories.yaml is spawned without them, with a warning.
    """
    found = {}
    for name in wanted:
        config = os.path.join(config_dir, f'{name}.yaml')
        if not os.path.isfile(config):
            raise ValueError(f'config_dir has no {name}.yaml for {name}: {config}')
        accessories = ''
        if VEHICLES[name][2]:
            accessories = os.path.join(config_dir, f'{name}_accessories.yaml')
            if not os.path.isfile(accessories):
                get_logger('robotx_2026').warning(
                    f'config_dir has no {name}_accessories.yaml: {name} has no accessories')
                accessories = ''
        found[name] = (config, accessories)
    return found


def robotx(context):
    """Return the simulation launch and one spawn launch per vehicle."""
    course = LaunchConfiguration('course').perform(context)
    if course not in COURSES:
        raise ValueError(f'course is one of {sorted(COURSES)}, not {course!r}')
    dx, dy = COURSES[course]
    use_composition = LaunchConfiguration('use_composition')
    config_dir = LaunchConfiguration('config_dir').perform(context)
    share = [FindPackageShare('kai_bringup'), '/config/robotx_2026/']
    wanted = wanted_vehicles(LaunchConfiguration('vehicles').perform(context))
    poses = start_poses(LaunchConfiguration('poses').perform(context))
    for name in sorted(set(poses) - set(wanted)):
        get_logger('robotx_2026').warning(
            f'poses has one for {name}, which vehicles does not spawn; ignored')
    configs = configs_in(config_dir, wanted) if config_dir else {}
    actions = [IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            [FindPackageShare('kai_bringup'), '/launch/simulation.launch.xml']),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'gazebo_gui': LaunchConfiguration('gazebo_gui'),
            'use_composition': use_composition,
        }.items())]
    for name in wanted:
        gazebo_pkg, pose, has_accessories = VEHICLES[name]
        x, y, z, yaw = poses.get(name, pose)
        if config_dir:
            config, accessories = [configs[name][0]], configs[name][1]
        else:
            config = [*share, f'{name}.yaml']
            accessories = [*share, f'{name}_accessories.yaml'] if has_accessories else ''
        # Each spawn in its own group, so what one instance derives from
        # its name does not leak into the next.
        actions.append(GroupAction([IncludeLaunchDescription(
            AnyLaunchDescriptionSource(
                [FindPackageShare('kai_bringup'), '/launch/spawn_vehicle.launch.xml']),
            launch_arguments={
                'name': name,
                'generator': [FindPackagePrefix(gazebo_pkg),
                              f'/lib/{gazebo_pkg}/configure_vehicle.py --config ',
                              *config],
                'accessories': accessories,
                'world': '',
                'x': str(x + dx), 'y': str(y + dy), 'z': str(z), 'yaw': str(yaw),
                'use_composition': use_composition,
                'sensor_transport': LaunchConfiguration('sensor_transport'),
                'cameras': LaunchConfiguration('cameras'),
                'camera_plugins': LaunchConfiguration('camera_plugins'),
            }.items())], scoped=True))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'course', default_value='a',
            description=f'The course whose pontoon the vehicles start at: {sorted(COURSES)}'),
        DeclareLaunchArgument(
            'gazebo_gui', default_value='true', description='Launch the Gazebo GUI'),
        DeclareLaunchArgument(
            'use_composition', default_value='true',
            description='Run Gazebo, the bridges and the state publishers in one container'),
        DeclareLaunchArgument(
            'sensor_transport', default_value='bridge',
            description='How the cameras and lidars reach ROS 2: bridge, or cpu / gpu '
                        '(gz_sensors_rosidl_buffer, data in CPU or GPU memory)'),
        DeclareLaunchArgument(
            'cameras', default_value='',
            description="Every camera's size and rate, <width>x<height>@<hz>; empty keeps "
                        "the vehicles' own"),
        DeclareLaunchArgument(
            'camera_plugins', default_value='',
            description='File of <plugin> elements (camera effects) added to every camera'),
        DeclareLaunchArgument(
            'vehicles', default_value=','.join(VEHICLES),
            description=f'The vehicles to spawn, comma separated, some of {sorted(VEHICLES)}'),
        DeclareLaunchArgument(
            'poses', default_value='',
            description='Other start poses, <vehicle>:<x>,<y>,<z>,<yaw>;..., finite numbers, as '
                        'at course a (moved with course:=); a vehicle without one starts at the '
                        'pontoon, and one for a vehicle not in vehicles:= is ignored, with a '
                        'warning'),
        DeclareLaunchArgument(
            'config_dir', default_value='',
            description='Directory of the <vehicle>.yaml and <vehicle>_accessories.yaml; '
                        'empty for config/robotx_2026. A vehicle without its <vehicle>.yaml '
                        'stops the launch; one without its accessories file is spawned '
                        'without them, with a warning'),
        DeclareLaunchArgument(
            'world', default_value=WORLD,
            description='Another file of the course, for measurements; the course itself by '
                        'default'),
        OpaqueFunction(function=robotx),
    ])
