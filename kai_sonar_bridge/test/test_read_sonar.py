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
read_sonar.py: the example consumer, on what the bridge publishes.

The pings come the way they do from Gazebo, without one: this test
publishes gz_sonar's messages on gz-transport, the installed sonar_bridge
converts them, and read_sonar.py, run as `ros2 run kai_sonar_bridge
read_sonar.py` runs it, prints what it reads. So the lines it prints are
checked against the pings sent, through the bridge's own conventions. The
functions that word a ping are also given messages built here, for the
cases one ping cannot show.
"""

from collections import namedtuple
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Vector3
from gz.maritime.sonar.sonar_detections_pb2 import SonarDetections as GzDetections
from gz.maritime.sonar.sonar_image_pb2 import SonarImage as GzImage
from gz.transport import Node
from marine_acoustic_msgs.msg import (DetectionFlag, ProjectedSonarImage, SonarDetections,
                                      SonarImageData)
import numpy as np
import pytest
import rclpy

LIB = Path(get_package_prefix('kai_sonar_bridge')) / 'lib' / 'kai_sonar_bridge'
sys.path.insert(0, str(LIB))

import read_sonar  # noqa: E402, I100, I202

# Runs a command with SIGINT at its default. A runner started in the
# background of a shell ignores SIGINT and its children inherit that;
# Python then never raises KeyboardInterrupt, and Ctrl-C would do nothing.
WITH_SIGINT = ('import os, signal, sys; signal.signal(signal.SIGINT, signal.SIG_DFL); '
               'os.execv(sys.argv[1], sys.argv[1:])')
# gz topic, ROS topic, kind and frame of each sonar the bridge is given.
SONARS = {
    'fan': ('/probe/fan', '/probe/fan/image', 'image', 'probe/fan_acoustic'),
    'side': ('/probe/side', '/probe/side/image', 'image', 'probe/side_acoustic'),
    'profiler': ('/probe/profiler', '/probe/profiler/detections', 'detections',
                 'probe/profiler_acoustic'),
}

Bridge = namedtuple('Bridge', 'process node publishers')


def start_reader(*args):
    """Start read_sonar.py in a process group of its own; return the process."""
    return subprocess.Popen(
        [sys.executable, '-c', WITH_SIGINT, str(LIB / 'read_sonar.py'), *args],
        stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, start_new_session=True)


def stop(proc):
    """Stop a process group that is still running, and reap its leader."""
    if proc.poll() is None:
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
    proc.wait(timeout=10)


@pytest.fixture(scope='module')
def bridge(request, tmp_path_factory):
    """
    Run the bridge on three sonars; return a gz-transport publisher for each.

    The bridge and this test's node share a gz-transport partition of their
    own. The bridge is stopped at the end of the module, and the end of its
    output printed.
    """
    partition = f'kai_sonar_bridge_{uuid.uuid4().hex[:8]}'
    with pytest.MonkeyPatch.context() as patch:
        patch.setenv('GZ_PARTITION', partition)
        node = Node()

    def as_list(index):
        return '[' + ', '.join(s[index] for s in SONARS.values()) + ']'
    log_path = tmp_path_factory.mktemp('bridge') / 'bridge.log'
    with open(log_path, 'w') as log:
        proc = subprocess.Popen(
            [str(LIB / 'sonar_bridge'), '--ros-args', '-p', f'gz_topics:={as_list(0)}',
             '-p', f'ros_topics:={as_list(1)}', '-p', f'kinds:={as_list(2)}',
             '-p', f'frame_ids:={as_list(3)}', '-p', 'view:=false'],
            env=dict(os.environ, GZ_PARTITION=partition), start_new_session=True,
            stdout=log, stderr=subprocess.STDOUT)

    def teardown():
        try:
            os.killpg(proc.pid, signal.SIGINT)
            proc.wait(timeout=10)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            stop(proc)
        print(f'\n--- bridge output ({log_path}) ---\n{log_path.read_text()[-3000:]}')

    request.addfinalizer(teardown)
    publishers = {
        name: node.advertise(gz_topic, GzDetections if kind == 'detections' else GzImage)
        for name, (gz_topic, _, kind, _) in SONARS.items()}
    return Bridge(proc, node, publishers)


def read_pings(bridge, name, message, pings=2, limit=60):
    """
    Return what read_sonar.py prints for `pings` pings of a sonar.

    The bridge listens to a sonar only while a ROS node listens to it, so
    the ping is published again and again until the reader has had its
    fill and ends by itself.
    """
    reader = start_reader(SONARS[name][1], '--pings', str(pings))
    try:
        deadline = time.monotonic() + limit
        while reader.poll() is None:
            assert bridge.process.poll() is None, 'the bridge ended'
            assert time.monotonic() < deadline, f'no {pings} pings read in {limit} s'
            bridge.publishers[name].publish(message)
            time.sleep(0.02)
        stdout, stderr = reader.communicate(timeout=10)
    finally:
        stop(reader)
    assert reader.returncode == 0, stderr
    return stdout.splitlines()


def gz_image(azimuths, ranges, levels, dtype):
    """Return a gz sonar image: `levels` is one row of samples per beam."""
    msg = GzImage()
    msg.header.stamp.sec = 12
    msg.ping = 7
    msg.frequency = 700e3
    msg.sound_speed = 1500.0
    msg.beam_count = len(azimuths)
    msg.sample_count = len(ranges)
    msg.azimuths.extend(azimuths)
    msg.ranges.extend(ranges)
    msg.data_type = GzImage.UINT8 if dtype == np.uint8 else GzImage.FLOAT32
    msg.data = np.asarray(levels, dtype=dtype).tobytes()
    return msg


def ros_image(bearings, ranges, levels, dtype=np.uint8):
    """
    Return a ProjectedSonarImage: `levels` is one row of beams per range.

    Each beam points at its bearing, degrees and positive to port, in the
    message's frame: Z along the acoustic axis, X up, so Y to starboard.
    """
    msg = ProjectedSonarImage()
    msg.header.frame_id = 'sonar_acoustic'
    msg.ranges = [float(r) for r in ranges]
    msg.beam_directions = [Vector3(x=0.0, y=-math.sin(math.radians(b)),
                                   z=math.cos(math.radians(b))) for b in bearings]
    msg.image.dtype = (SonarImageData.DTYPE_UINT8 if dtype == np.uint8
                       else SonarImageData.DTYPE_FLOAT32)
    msg.image.beam_count = len(bearings)
    msg.image.data = np.asarray(levels, dtype=dtype).tobytes()
    return msg


def test_an_image_is_unpacked_range_by_beam():
    """The samples come back as (ranges, beams), in the type the message names."""
    levels = [[1, 2, 3], [4, 5, 6]]
    image = read_sonar.image_array(ros_image([30, 0, -30], [1, 2], levels))
    assert image.dtype == np.uint8 and image.tolist() == levels
    decibels = [[-40.0], [-12.5], [-30.0]]
    image = read_sonar.image_array(ros_image([0], [1, 2, 3], decibels, np.float32))
    assert image.dtype == np.float32 and image.tolist() == decibels


def test_the_brightest_echo_is_given_its_range_and_its_side():
    """An echo is worded to port, to starboard or on axis by the beam it is brightest in."""
    for beam, where in ((0, '30.0 deg to port'), (1, 'on axis'), (2, '30.0 deg to starboard')):
        levels = np.full((4, 3), 10)
        levels[2, beam] = 90
        line = read_sonar.describe_image(ros_image([30, 0, -30], [0.5, 1.0, 1.5, 2.0], levels))
        assert line == ('frame sonar_acoustic: 3 beams x 4 samples, 0.50 to 2.00 m, uint8; '
                        f'brightest 90.0 at 1.50 m, {where}')
    # A sidescan side is one beam of levels in dB: nothing to say of its bearing.
    line = read_sonar.describe_image(
        ros_image([0], [1, 2, 3], [[-40.0], [-12.5], [-30.0]], np.float32))
    assert line == ('frame sonar_acoustic: 1 beams x 3 samples, 1.00 to 3.00 m, float32; '
                    'brightest -12.5 at 2.00 m')


def test_the_first_five_good_soundings_are_listed():
    """Rejected soundings are counted but not listed, and no more than five are."""
    msg = SonarDetections()
    msg.header.frame_id = 'profiler_acoustic'
    msg.ping_info.sound_speed = 1500.0
    angles = [-40, -30, -20, -10, 0, 10, 20, 30]
    msg.rx_angles = [math.radians(a) for a in angles]
    # Each sounding on a flat seabed 6 m under the sonar.
    msg.two_way_travel_times = [2 * 6.0 / math.cos(math.radians(a)) / 1500.0 for a in angles]
    msg.flags = [DetectionFlag(flag=1 if a == -30 else 0) for a in angles]
    lines = read_sonar.describe_detections(msg).splitlines()
    assert lines[0] == 'frame profiler_acoustic: 8 soundings, 7 good'
    assert lines[1:] == [
        '   -40.0 deg (+ starboard): range  7.83 m, across  -5.03 m, depth  6.00 m',
        '   -20.0 deg (+ starboard): range  6.39 m, across  -2.18 m, depth  6.00 m',
        '   -10.0 deg (+ starboard): range  6.09 m, across  -1.06 m, depth  6.00 m',
        '     0.0 deg (+ starboard): range  6.00 m, across   0.00 m, depth  6.00 m',
        '    10.0 deg (+ starboard): range  6.09 m, across   1.06 m, depth  6.00 m']


def test_an_imaging_ping_is_read_through_the_bridge(bridge):
    """A ping brightest 3 m out on a beam 0.25 rad to port is printed as that, once per ping."""
    levels = np.full((5, 4), 20)
    levels[3, 2] = 200
    # Beams from starboard to port, as the sensor sends them: +y, to port, is positive.
    ping = gz_image([-0.5, -0.25, 0.0, 0.25, 0.5], [1.0, 2.0, 3.0, 4.0], levels, np.uint8)
    assert read_pings(bridge, 'fan', ping) == [
        'frame probe/fan_acoustic: 5 beams x 4 samples, 1.00 to 4.00 m, uint8; '
        'brightest 200.0 at 3.00 m, 14.3 deg to port'] * 2


def test_a_sidescan_line_is_read_through_the_bridge(bridge):
    """One beam of float levels in dB is printed with its brightest sample and no bearing."""
    ping = gz_image([0.0], [1.0, 2.0, 3.0, 4.0], [[-40.0, -12.5, -30.0, -35.0]], np.float32)
    assert read_pings(bridge, 'side', ping, pings=1) == [
        'frame probe/side_acoustic: 1 beams x 4 samples, 1.00 to 4.00 m, float32; '
        'brightest -12.5 at 2.00 m']


def test_soundings_are_read_through_the_bridge(bridge):
    """A sounding to port in Gazebo is a negative angle here; a rejected one is left out."""
    ping = GzDetections()
    ping.header.stamp.sec = 12
    ping.sound_speed = 1500.0
    # To port, straight down (rejected) and to starboard, in the sensor's frame.
    ping.angles.extend([0.3, 0.0, -0.6])
    ping.travel_times.extend([0.02, 0.016, 0.024])
    ping.intensities.extend([1.0, 1.0, 1.0])
    ping.flags.extend([0, 1, 0])
    assert read_pings(bridge, 'profiler', ping) == [
        'frame probe/profiler_acoustic: 3 soundings, 2 good',
        '   -17.2 deg (+ starboard): range 15.00 m, across  -4.43 m, depth 14.33 m',
        '    34.4 deg (+ starboard): range 18.00 m, across  10.16 m, depth 14.86 m'] * 2


def test_the_reader_waits_for_pings_and_ends_quietly_when_interrupted():
    """On a silent topic it prints nothing and keeps listening; Ctrl-C ends it with 0."""
    topic = '/probe/silent/image'
    reader = start_reader(topic)
    rclpy.init()
    try:
        node = rclpy.create_node('read_sonar_test')
        deadline = time.monotonic() + 30
        while node.count_subscribers(topic) == 0:
            assert reader.poll() is None, reader.stderr.read()
            assert time.monotonic() < deadline, 'the reader never subscribed'
            time.sleep(0.05)
        # Best effort, the QoS of sensor data.
        info = node.get_subscriptions_info_by_topic(topic)[0]
        assert info.topic_type == 'marine_acoustic_msgs/msg/ProjectedSonarImage'
        assert info.qos_profile.reliability == rclpy.qos.ReliabilityPolicy.BEST_EFFORT
        reader.send_signal(signal.SIGINT)
        stdout, stderr = reader.communicate(timeout=20)
    finally:
        stop(reader)
        rclpy.shutdown()
    assert reader.returncode == 0, stderr
    assert stdout == ''
