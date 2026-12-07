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
robotx_2026.launch.py, end to end: the three vehicles at a course's pontoon.

test_robotx_2026.py checks the launch's numbers and configs against the
world and the vehicle packages without a simulation. Here the launch runs,
headless and at a course other than the default: the vehicles are in the
world where that course has its pontoon, every sensor of their suites has a
topic under the vehicle's name, the sensors that need no rendering deliver
data on both sides of the bridge, and a course the world does not have is
refused before anything starts.

The vehicle packages have no rosdep keys, so a workspace without them skips
this module rather than failing it.
"""

import math
import os
import subprocess
import tempfile
import uuid

from conftest import launch_sim, poll_until, stop_ros_daemon
import pytest
from test_multi_vehicle_demo import gz, MISSING, model_pose, nodes, ros, stop, wait_sim_seconds
from test_robotx_2026 import EXPECTED, launch_file

# A mark, not pytest.skip(): see test_multi_vehicle_demo.py.
pytestmark = pytest.mark.skipif(MISSING is not None,
                                reason=f'the launch needs every vehicle package: {MISSING}')

COURSE = 'c'
# A sensor of each vehicle that needs no rendering, and a field of its message.
ALIVE = {
    'blueboat': ('imu', 'linear_acceleration'),
    'bluerov2': ('pressure', 'pressure'),
    'x500': ('gps/fix', 'latitude_deg'),
}


@pytest.fixture(scope='module')
def sim(request):
    """Bring the launch up headless on isolated domains; return the env."""
    env = dict(os.environ,
               GZ_PARTITION=f'test_{uuid.uuid4().hex[:8]}',
               ROS_DOMAIN_ID=str(int(uuid.uuid4().hex[:2], 16) % 100 + 1),
               ROS_HOME=tempfile.mkdtemp(prefix='kai_robotx_2026_'))
    # Added before the launch so it runs after the launch is down.
    request.addfinalizer(lambda: stop_ros_daemon(env))
    launch_sim(request, 'robotx 2026 launch',
               ['ros2', 'launch', 'kai_bringup', 'robotx_2026.launch.py',
                f'course:={COURSE}', 'gazebo_gui:=false'],
               env, ready=lambda e: all(f'/{v}/robot_state_publisher' in nodes(e)
                                        for v in launch_file.VEHICLES), stop=stop)
    poll_until(lambda: all(v in gz(env, 'model', '--list')[1] for v in launch_file.VEHICLES),
               90, lambda: f'vehicles missing; models:\n{gz(env, "model", "--list")[1]}')
    return env


def test_the_vehicles_are_at_the_pontoon_of_the_course_asked_for(sim):
    """The X500 stands on that course's platform; the boat and the ROV float beside it."""
    wait_sim_seconds(sim, 5)
    dx, dy = launch_file.COURSES[COURSE]
    for name, (_, (x, y, z, _), _) in launch_file.VEHICLES.items():
        at = model_pose(sim, name)
        off = math.hypot(at[0] - (x + dx), at[1] - (y + dy))
        # The quad stands still; the two in the water ride the waves at their moorings.
        assert off < (0.3 if name == 'x500' else 3.0), \
            f'{name} is {off:.1f} m from where course {COURSE} starts it'
        # And nowhere near the default course's pontoon, two courses away.
        assert math.hypot(at[0] - x, at[1] - y) > 60, f'{name} is at course a'
    # On the platform, not through it or above it.
    assert model_pose(sim, 'x500')[2] == pytest.approx(launch_file.VEHICLES['x500'][1][2], abs=0.2)


def test_every_sensor_of_the_suites_has_its_topic(sim):
    """Each vehicle's own sensors and its accessories', under the vehicle's name."""
    needed = [f'/{name}/{topic}' for name, (topics, _) in EXPECTED.items() for topic in topics]

    def missing():
        listed = gz(sim, 'topic', '-l')[1].split()
        return [t for t in needed if not any(g == t or g.startswith(t + '/') for g in listed)]

    poll_until(lambda: not missing(), 60, lambda: f'no Gazebo topic for {missing()}')


@pytest.mark.parametrize('vehicle', sorted(ALIVE))
def test_a_sensor_of_each_vehicle_delivers_on_both_sides_of_the_bridge(sim, vehicle):
    """In Gazebo, and in ROS once something subscribes: the bridges are lazy."""
    topic, field = ALIVE[vehicle]
    code, out, err = gz(sim, 'topic', '-e', '-t', f'/{vehicle}/{topic}', '-n', '1', timeout=30)
    assert code == 0 and field in out, f'no data on /{vehicle}/{topic} in Gazebo\n{err}'
    code, out, err = ros(sim, 'topic', 'echo', '--once', f'/{vehicle}/{topic}', timeout=60)
    assert code == 0 and 'header:' in out, f'no data on /{vehicle}/{topic} in ROS\n{err}'
    assert f'frame_id: {vehicle}/' in out, 'the frame is not under the name of the vehicle'


def test_the_clock_has_one_publisher(sim):
    """Three vehicles and one simulation: the bridges of the vehicles leave the clock alone."""
    code, out, err = ros(sim, 'topic', 'info', '/clock')
    assert code == 0 and 'Publisher count: 1' in out, f'{out}\n{err}'


def test_a_course_the_world_does_not_have_is_refused():
    """The launch ends with the courses there are, and starts nothing."""
    env = dict(os.environ,
               GZ_PARTITION=f'test_{uuid.uuid4().hex[:8]}',
               ROS_DOMAIN_ID=str(int(uuid.uuid4().hex[:2], 16) % 100 + 1),
               ROS_HOME=tempfile.mkdtemp(prefix='kai_robotx_2026_'))
    out = subprocess.run(
        ['ros2', 'launch', 'kai_bringup', 'robotx_2026.launch.py', 'course:=z',
         'gazebo_gui:=false'],
        env=env, capture_output=True, text=True, timeout=60)
    assert out.returncode != 0
    assert "course is one of ['a', 'b', 'c', 'd'], not 'z'" in out.stdout + out.stderr
    assert 'blueboat' not in gz(env, 'model', '--list')[1]
