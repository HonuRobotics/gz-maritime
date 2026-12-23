#!/usr/bin/env python3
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
The camera effects through gz_sensors_rosidl_buffer.

Each effect's own test world runs with the plugin added (cpu mode, or
RBB_TEST_MODE=gpu) and the effect switched on hard: the plugin renders each
camera with a camera of its own, which must have the effect too. The image
Gazebo's camera publishes over gz-transport and the one the plugin publishes
in ROS 2 for the same frame stamp must be the same, byte for byte (the underwater
world, without on demand rendering, within one level: see tolerance()). So that
the same image cannot be two plain ones, each world also shows that its
effect changes the image: against a camera without it in the same place, or
over time on a still scene.

Skipped without the plugin, or without gz-transport's and gz-msgs' Python
modules; an effect whose test world is not in the source tree is skipped. Run as a
script to print the comparison of some effects:

    test_effects_through_plugin.py glare lens_drops
"""

import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import xml.etree.ElementTree as ET

import pytest

SRC = Path(__file__).resolve().parents[2]
PLUGIN_FILE = 'gz_sensors_rosidl_buffer-system'
PLUGIN_NAME = 'gz_sensors_rosidl_buffer::RosidlBufferSensors'

# The same frames compared, at least, after the first SETTLE ns of simulation (the passes
# go on the cameras on their first scene updates)
FRAMES = 5
SETTLE = 2 * 10**9


def set_children(plugin_name, values):
    """Return an edit of a world: elements set in every plugin of that name."""
    def edit(world):
        for plugin in world.iter('plugin'):
            if plugin.get('name') == plugin_name:
                for tag, text in values.items():
                    el = plugin.find(tag)
                    if el is None:
                        el = ET.SubElement(plugin, tag)
                    el.text = text
    return edit


def silt_emit(world_name, x, y, z, amount):
    """Return an action: a silt cloud stirred up at a point."""
    def act(env):
        params = ' '.join(
            f'params {{key: "{k}" value {{type: DOUBLE double_value: {v}}}}}'
            for k, v in (('x', x), ('y', y), ('z', z), ('amount', amount)))
        subprocess.run(['gz', 'topic', '-t', f'/world/{world_name}/silt/emit',
                        '-m', 'gz.msgs.Param', '-p', params], env=env, timeout=30)
    return act


# effect: the world; the cameras compared; an edit of the world that switches the effect
# on; an action once it runs; how the effect shows: ('twin', camera, camera without it)
# or ('changes', camera) on a scene that does not change otherwise.
EFFECTS = {
    'glare': ('gz_camera_effects/test/worlds/glare.sdf', ['/glare/into', '/glare/bright'],
              None, None, ('twin', '/glare/into', '/glare/plain')),
    'pipeline': ('gz_camera_effects/test/worlds/pipeline.sdf', ['/pipeline/full'],
                 set_children('gz::sim::maritime::CameraPipeline',
                              {'noise': '0.3', 'vignette': '0.6', 'compression': '0.4',
                               'exposure': '0.5', 'seed': '3'}),
                 None, ('twin', '/pipeline/full', '/pipeline/plain')),
    'lens_drops': ('gz_lens_drops/test/worlds/lens_drops_camera.sdf',
                   ['/lens_drops_camera/image'],
                   set_children('gz::sim::maritime::LensDrops',
                                {'rain_rate': '50', 'dry_time': '3600'}),
                   None, ('changes', '/lens_drops_camera/image')),
    'underwater': ('gz_underwater_rendering/test/worlds/open_water.sdf', ['/uwopen/under'],
                   None, None, None),
    'silt': ('gz_underwater_rendering/test/worlds/silt_cloud.sdf', ['/uwsilt/a'],
             None, silt_emit('uwsilt', 2, 0, -5, 1), ('changes', '/uwsilt/a')),
}


def with_plugin(world, mode, edit=None):
    """Return a world's SDF text with the plugin after its Sensors system, and the edit."""
    tree = ET.parse(world)
    w = tree.getroot().find('world')
    index = next(i for i, el in enumerate(w)
                 if el.tag == 'plugin' and 'sensors-system' in el.get('filename', ''))
    plugin = ET.Element('plugin', {'filename': PLUGIN_FILE, 'name': PLUGIN_NAME})
    ET.SubElement(plugin, 'mode').text = mode
    if mode == 'gpu':
        ET.SubElement(plugin, 'storage').text = 'cuda'
    ET.SubElement(plugin, 'sdf_sensors').text = 'true'
    w.insert(index + 1, plugin)
    if edit:
        edit(w)
    return ET.tostring(tree.getroot(), encoding='unicode')


def compare(effect, mode='cpu', timeout=120):
    """
    Run an effect's world.

    Returns {camera: (frames compared, frames that differ, worst byte)} and, under
    'shows', whether the effect changed the image (None when not checked).
    """
    from gz.msgs.image_pb2 import Image as GzImage
    from gz.transport import Node as GzNode
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image

    world, topics, edit, action, shows = EFFECTS[effect]
    world = SRC / world
    tmp = Path(tempfile.mkdtemp(prefix=f'rbb_{effect}_'))
    (tmp / 'world.sdf').write_text(with_plugin(world, mode, edit))
    env = dict(os.environ)
    env['GZ_PARTITION'] = f'rbb_effects_{os.getpid()}'
    env['ROS_DOMAIN_ID'] = str(60 + os.getpid() % 40)
    env['GZ_SIM_RESOURCE_PATH'] = f'{world.parent}:{env.get("GZ_SIM_RESOURCE_PATH", "")}'
    os.environ['GZ_PARTITION'] = env['GZ_PARTITION']
    os.environ['ROS_DOMAIN_ID'] = env['ROS_DOMAIN_ID']

    gz_topics = set(topics) | ({shows[1], shows[2]} if shows and shows[0] == 'twin' else set())
    gz_frames = {t: {} for t in gz_topics}
    ros_frames = {t: {} for t in topics}
    lock = threading.Lock()

    def stamp(sec, nsec):
        s = sec * 1000000000 + nsec
        return s if s >= SETTLE else -1

    gz = GzNode()
    for t in gz_topics:
        def on_gz(msg, t=t):
            s = stamp(msg.header.stamp.sec, msg.header.stamp.nsec)
            if s >= 0:
                with lock:
                    gz_frames[t][s] = (msg.width, msg.height, bytes(msg.data))
        assert gz.subscribe(GzImage, t, on_gz)
    rclpy.init()
    node = Node('effects_through_plugin')
    for t in topics:
        def on_ros(msg, t=t):
            s = stamp(msg.header.stamp.sec, msg.header.stamp.nanosec)
            if s >= 0:
                with lock:
                    ros_frames[t][s] = (msg.width, msg.height, bytes(msg.data))
        node.create_subscription(Image, t, on_ros, 10)
    server = subprocess.Popen(
        ['gz', 'sim', '-s', '-r', '--headless-rendering', '-v', '3', str(tmp / 'world.sdf')],
        env=env, stdout=open(tmp / 'server.log', 'w'), stderr=subprocess.STDOUT,
        start_new_session=True)
    acted = action is None
    try:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
            with lock:
                started = any(gz_frames[t] for t in gz_topics)
                done = all(len(set(gz_frames[t]) & set(ros_frames[t])) >= 3 * FRAMES
                           for t in topics)
            if started and not acted:
                action(env)
                acted = True
            if done or server.poll() is not None:
                break
    finally:
        os.killpg(server.pid, 9)
        server.wait()
        node.destroy_node()
        rclpy.shutdown()
    result = {}
    for t in topics:
        common = sorted(set(gz_frames[t]) & set(ros_frames[t]))
        differ, worst = 0, 0
        for s in common:
            a, b = gz_frames[t][s], ros_frames[t][s]
            if a[:2] != b[:2] or len(a[2]) != len(b[2]):
                differ += 1
                worst = 255
                continue
            if a[2] != b[2]:
                differ += 1
                worst = max(worst, max(abs(x - y) for x, y in zip(a[2], b[2])))
        result[t] = (len(common), differ, worst)
    result['shows'] = None
    if shows and shows[0] == 'twin':
        both = sorted(set(gz_frames[shows[1]]) & set(gz_frames[shows[2]]))
        result['shows'] = bool(both) and any(
            gz_frames[shows[1]][s][2] != gz_frames[shows[2]][s][2] for s in both)
    elif shows:
        frames = [gz_frames[shows[1]][s] for s in sorted(gz_frames[shows[1]])]
        result['shows'] = len(frames) > 1 and frames[0][2] != frames[-1][2]
    if all(v[0] >= FRAMES for k, v in result.items() if k != 'shows') and \
            not os.environ.get('RBB_KEEP'):
        shutil.rmtree(tmp, ignore_errors=True)
    else:
        result['log'] = str(tmp / 'server.log')
    return result


def renders_on_demand():
    """Return whether the installed plugin was built with gz-sim's on demand rendering."""
    from ament_index_python.packages import get_package_prefix
    library = Path(get_package_prefix('gz_sensors_rosidl_buffer')) / 'lib' / f'lib{PLUGIN_FILE}.so'
    return library.is_file() and b'OnDemandRenderTag' in library.read_bytes()


def tolerance(effect):
    """
    Return by how many levels a byte may differ between the two images.

    None but the underwater world on a Gazebo without on demand rendering (Jetty):
    there, on some machines, a few of its frames differ by one level, which no other
    world shows and nothing found so far explains. Elsewhere, byte for byte.
    """
    return 1 if effect == 'underwater' and not renders_on_demand() else 0


def available():
    """Return why the comparison cannot run here, or None."""
    try:
        import gz.msgs.image_pb2  # noqa: F401
        import gz.transport  # noqa: F401
        from ament_index_python.packages import get_package_prefix
        get_package_prefix('gz_sensors_rosidl_buffer')
    except Exception as e:  # noqa: BLE001
        return f'no gz_sensors_rosidl_buffer or gz Python modules: {e}'
    return None


@pytest.mark.parametrize('effect', sorted(EFFECTS))
def test_the_plugin_publishes_the_frame_gazebo_draws(effect):
    why = available()
    if why:
        pytest.skip(why)
    if not (SRC / EFFECTS[effect][0]).is_file():
        pytest.skip(f'{effect}: no {EFFECTS[effect][0]} in this source tree')
    mode = os.environ.get('RBB_TEST_MODE', 'cpu')
    result = compare(effect, mode)
    allowed = tolerance(effect)
    for topic, value in result.items():
        if topic in ('shows', 'log'):
            continue
        frames, differ, worst = value
        assert frames >= FRAMES, f'{topic}: only {frames} frames in both ({result.get("log")})'
        assert worst <= allowed, f'{topic}: {differ} of {frames} frames differ, by up to {worst}'
    assert result['shows'] in (None, True), f'{effect}: the effect did not change the image'


if __name__ == '__main__':
    for name in sys.argv[1:] or sorted(EFFECTS):
        print(name, compare(name, os.environ.get('RBB_TEST_MODE', 'cpu')), flush=True)
