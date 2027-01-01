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
How a vehicle instance's cameras and lidars reach ROS 2.

  bridge   Gazebo's sensors, gz-transport and ros_gz_bridge (the default).
  cpu      gz_sensors_rosidl_buffer publishes them from Gazebo's render
           thread, in CPU memory.
  gpu      the same, the data left in GPU memory (CUDA, cuda_buffer): a node
           that asks for it reads it there, any other node gets a CPU copy.

With cpu or gpu the plugin goes into the instance's model.sdf as a model
plugin, which takes the model's SDF sensors of the kinds it makes, and their
entries leave ros_gz_bridge.yaml: a camera both bridged and published by the
plugin would be rendered twice. The topics, message types and frames stay
those of the bridge; the plugin names its topics as Gazebo does, so an
instance whose bridge maps a sensor topic to another ROS name is refused,
not renamed.
"""

from pathlib import Path
import posixpath
import re
import xml.etree.ElementTree as ET

import yaml

TRANSPORTS = ('bridge', 'cpu', 'gpu')
PLUGIN_FILE = 'gz_sensors_rosidl_buffer-system'
PLUGIN_NAME = 'gz_sensors_rosidl_buffer::RosidlBufferSensors'
GZ_NS = 'http://gazebosim.org/schema'
ET.register_namespace('gz', GZ_NS)

# The SDF sensor types the plugin makes (its <sdf_sensors>), with sdformat's
# aliases, each with the kind of topics it publishes.
KINDS = {
    'camera': 'camera', 'wideanglecamera': 'camera', 'wide_angle_camera': 'camera',
    'thermal_camera': 'camera', 'thermal': 'camera',
    'depth_camera': 'depth', 'depth': 'depth',
    'rgbd_camera': 'rgbd', 'rgbd': 'rgbd',
    'segmentation_camera': 'segmentation', 'segmentation': 'segmentation',
    'boundingbox_camera': 'boundingbox', 'boundingbox': 'boundingbox',
    'gpu_lidar': 'lidar', 'gpu_ray': 'lidar',
}
CAMERAS = {t for t, kind in KINDS.items() if kind != 'lidar'}
LIDARS = {t for t, kind in KINDS.items() if kind == 'lidar'}
TAKEN = CAMERAS | LIDARS
# A sensor's topics as suffixes of its base topic T, as gz-sensors names them
# (the table of the plugin's README); '' is T itself.
SUFFIXES = {
    'camera': ('',),
    'depth': ('', '/points'),
    'rgbd': ('/image', '/depth_image', '/points', '/camera_info'),
    'segmentation': ('/colored_map', '/labels_map', '/camera_info'),
    'boundingbox': ('', '_image'),
    'lidar': ('', '/points'),
}
# The kinds whose CameraInfo is next to T: T's last part replaced by camera_info.
INFO_NEXT_TO_TOPIC = {'camera', 'depth', 'boundingbox'}


class TransportError(Exception):
    """The transport cannot be applied to the instance; the message says why."""


def ros_name(topic):
    """Return a gz-transport topic as the plugin names it in ROS 2: one slash between parts."""
    parts = [p for p in topic.split('/') if p]
    return '/' + '/'.join(parts)


def bridge_ros_name(entry, namespace):
    """Return the absolute ROS name of a bridge entry run in /<namespace>."""
    name = entry.get('ros_topic_name') or entry.get('gz_topic_name', '')
    return ros_name(name if name.startswith('/') else f'{namespace}/{name}')


def sensor_topics(sensor):
    """Return (topic, camera_info_topic) as written in a sensor; empty when not given."""
    topic = (sensor.findtext('topic') or '').strip()
    info = (sensor.findtext('camera/camera_info_topic') or '').strip()
    return topic, info


def owns(sensor, link, gz_topic):
    """
    Return whether a gz topic is one of a sensor's, as gz-sensors names them.

    Only the sensor's own topics count, not every topic under its topic: an
    IMU on <camera>/imu is not the camera's.
    """
    topic, info = sensor_topics(sensor)
    gz = ros_name(gz_topic)
    if info and gz == ros_name(info):
        return True
    if not topic or topic == '__default__':
        # Gazebo's default topics are under the sensor's scoped name
        return f'/link/{link}/sensor/{sensor.get("name")}/' in gz + '/'
    kind = KINDS[sensor.get('type')]
    base = ros_name(topic)
    names = {ros_name(base + suffix) for suffix in SUFFIXES[kind]}
    if not info and kind in INFO_NEXT_TO_TOPIC:
        names.add(ros_name(posixpath.dirname(base) + '/camera_info'))
    return gz in names


def model_files(model_path):
    """
    Return [(path, tree)] of an instance's model.sdf and the files it includes.

    mount_accessories.py keeps a vehicle's own model as vehicle.sdf, merged into
    model.sdf by an <include> with a file:// URI: its sensors are the vehicle's.
    """
    found, seen = [], set()

    def visit(path):
        path = Path(path).resolve()
        if path in seen or not path.is_file():
            return
        seen.add(path)
        tree = ET.parse(path)
        found.append((path, tree))
        for include in tree.getroot().iter('include'):
            uri = (include.findtext('uri') or '').strip()
            if uri.startswith('file://'):
                visit(uri[len('file://'):])
            elif uri and '://' not in uri:
                visit(path.parent / uri)

    visit(model_path)
    return found


def write(path, tree):
    tree.write(path, encoding='unicode', xml_declaration=True)


def edit_cameras(model_path, size_rate='', plugins_xml=''):
    """
    Set every camera's size and rate and add plugins to them, in the instance's files.

    Only files in the instance's directory, that of model_path, are edited: a
    camera in a file it includes from elsewhere (a package's share, a source
    tree) is refused rather than changed there.
    """
    instance_dir = Path(model_path).resolve().parent
    changed = []
    for path, tree in model_files(model_path):
        edited = False
        if size_rate:
            edited |= set_cameras(tree.getroot(), size_rate) > 0
        if plugins_xml:
            edited |= bool(add_camera_plugins(tree.getroot(), plugins_xml))
        if not edited:
            continue
        if not path.is_relative_to(instance_dir):
            raise TransportError(
                f'{path} has cameras, but it is not in the instance directory '
                f"{instance_dir}: cameras and camera_plugins only edit the instance's files")
        changed.append((path, tree))
    for path, tree in changed:
        write(path, tree)


def taken_sensors(model):
    """Return (sensor, link name) for each sensor of the model the plugin makes."""
    found = []
    for link in model.iter('link'):
        for sensor in link.findall('sensor'):
            if sensor.get('type') in TAKEN:
                found.append((sensor, link.get('name')))
    return found


def set_cameras(model, size_rate):
    """Give every camera of the model a size and rate, `<width>x<height>@<hz>`."""
    match = re.fullmatch(r'(\d+)x(\d+)@(\d+(?:\.\d+)?)', size_rate or '')
    if not match:
        raise TransportError(f'cameras must be <width>x<height>@<hz>, not {size_rate!r}')
    width, height, rate = match.groups()
    changed = 0
    for sensor in model.iter('sensor'):
        if sensor.get('type') not in CAMERAS:
            continue
        image = sensor.find('camera/image')
        if image is None:
            camera = sensor.find('camera')
            if camera is None:
                camera = ET.SubElement(sensor, 'camera')
            image = ET.SubElement(camera, 'image')
        for tag, value in (('width', width), ('height', height)):
            el = image.find(tag)
            if el is None:
                el = ET.SubElement(image, tag)
            el.text = value
        el = sensor.find('update_rate')
        if el is None:
            el = ET.SubElement(sensor, 'update_rate')
        el.text = rate
        changed += 1
    return changed


def add_camera_plugins(model, plugins_xml):
    """
    Add plugins to every `<sensor type="camera">` of a model: camera effects, say.

    plugins_xml is the text of one or more <plugin> elements. Returns the cameras changed.
    """
    try:
        plugins = list(ET.fromstring(f'<plugins>{plugins_xml}</plugins>'))
    except ET.ParseError as e:
        raise TransportError(f'the camera plugins are not XML: {e}') from e
    if not plugins or any(p.tag != 'plugin' for p in plugins):
        raise TransportError('the camera plugins must be <plugin> elements')
    changed = []
    for sensor in model.iter('sensor'):
        if sensor.get('type') != 'camera':
            continue
        for plugin in plugins:
            sensor.append(ET.fromstring(ET.tostring(plugin)))
        changed.append(sensor.get('name'))
    return changed


def renders_on_demand():
    """
    Return whether the installed plugin was built with gz-sim's on demand rendering.

    Without it (gazebosim/gz-sim#4405, Gazebo Rotary) the plugin makes Gazebo
    update the scene at every step, and cpu or gpu are slower than the bridge.
    None when the plugin is not found.
    """
    from ament_index_python.packages import get_package_prefix, PackageNotFoundError
    try:
        prefix = Path(get_package_prefix('gz_sensors_rosidl_buffer'))
    except PackageNotFoundError:
        return None
    library = prefix / 'lib' / f'lib{PLUGIN_FILE}.so'
    if not library.is_file():
        return None
    return b'OnDemandRenderTag' in library.read_bytes()


def apply(model_path, bridge_path, name, transport, storage='cuda'):
    """
    Apply a transport to an instance's model.sdf and ros_gz_bridge.yaml, in place.

    Returns the names of the sensors the plugin takes (none for bridge).
    """
    if transport not in TRANSPORTS:
        raise TransportError(f'sensor transport must be one of {", ".join(TRANSPORTS)}, '
                             f'not {transport!r}')
    if transport == 'bridge':
        return []
    files = model_files(model_path)
    if not files:
        raise TransportError(f'no such file: {model_path}')
    tree = files[0][1]
    model = tree.getroot().find('model')
    if model is None:
        raise TransportError(f'{model_path} has no <model>')
    taken = []
    for _, t in files:
        taken += taken_sensors(t.getroot())
    if not taken:
        return []

    entries = []
    if bridge_path is not None and bridge_path.is_file():
        entries = yaml.safe_load(bridge_path.read_text()) or []
    kept, dropped = [], []
    for entry in entries:
        gz = entry.get('gz_topic_name', '')
        owner = next(((s, link) for s, link in taken if owns(s, link, gz)), None)
        (dropped if owner else kept).append((entry, owner))
    for entry, (sensor, _) in dropped:
        want = bridge_ros_name(entry, name)
        got = ros_name(entry['gz_topic_name'])
        if want != got:
            raise TransportError(
                f'sensor {sensor.get("name")}: the bridge publishes {entry["gz_topic_name"]} as '
                f'{want}; gz_sensors_rosidl_buffer would publish it as {got}')

    plugin = ET.SubElement(model, 'plugin', {'filename': PLUGIN_FILE, 'name': PLUGIN_NAME})
    ET.SubElement(plugin, 'mode').text = transport
    if transport == 'gpu':
        ET.SubElement(plugin, 'storage').text = storage
    write(files[0][0], tree)
    if bridge_path is not None and bridge_path.is_file():
        bridge_path.write_text(yaml.safe_dump([e for e, _ in kept], sort_keys=False))
    return [s.get('name') for s, _ in taken]
