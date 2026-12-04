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
Mount accessories on a vehicle instance: any SDF model, on any frame.

An accessory is a model of its own (a lidar, a stereo camera, a hydrophone)
that knows nothing about the vehicle carrying it, and the vehicle's model
repository knows nothing about the accessory. A list says what goes where:

    - name: lidar                     # the mount: topics and frames carry it
      model: model://velodyne_vlp16   # model:// URI, a model directory or an SDF file
      parent: base_link_mast          # a frame of the vehicle (default: base_link)
      xyz: "0 0 0.3"                  # pose in the parent frame (default: zeros)
      rpy: "0 0 0"

Given an instance directory holding model.sdf and, when the vehicle has them,
robot.urdf and ros_gz_bridge.yaml (what instantiate_vehicle.py writes), this

  * keeps the vehicle's model as vehicle.sdf and writes a model.sdf that
    merges it and holds each accessory as a nested model, fixed to its
    parent frame. The vehicle's own model is not edited, but for one
    case: a model that merges robot.urdf is pointed at a copy of it,
    vehicle.urdf, from before the accessories' frames went in.
  * names what each accessory publishes after the robot and the mount: a
    sensor's topic is <robot>/<mount>/<sensor> and its frame
    <robot>/<mount>_<sensor>, whatever the accessory model called them, so
    two robots, or two mounts on one robot, never share a name.
  * adds the accessory's frames to robot.urdf, so TF carries them: <mount>
    at the mount pose, <mount>_<link> per link, <mount>_<sensor> per sensor.
  * adds a lazy bridge entry per sensor topic, from the sensor's type. A
    sensor of a type it has no topics for is named all the same and left
    for the vehicle's own bridge entries.

An accessory weighs what its model says: the vehicle sits lower, and a
vehicle trimmed from its own mass is no longer trimmed. A plugin inside an
accessory keeps the topics it names, so give it none and let Gazebo scope
them by the model.

    mount_accessories.py --name blueboat --dir <instance dir> --accessories <list.yaml>
"""

import argparse
import math
import os
import pathlib
import re
import shutil
import sys
import xml.etree.ElementTree as ET

import yaml

GZ_NS = 'http://gazebosim.org/schema'
ET.register_namespace('gz', GZ_NS)

KEYS = {'name', 'model', 'parent', 'xyz', 'rpy'}
# A robot's or a mount's name is a Gazebo model name, a topic prefix, a ROS
# namespace and a TF frame prefix at once, so it is held to the strictest of
# those. instantiate_vehicle.py holds the robot's name to it too.
NAME = re.compile(r'^[A-Za-z][A-Za-z0-9_]*$')
# The name the vehicle's own model takes inside the merged model.
VEHICLE = 'vehicle'
# Model level elements a merged include does not bring with it.
MODEL_ELEMENTS = ('static', 'self_collide', 'allow_auto_disable', 'enable_wind')
# Elements holding a path that an SDF file may give relative to itself.
PATH_TAGS = {'uri', 'albedo_map', 'normal_map', 'roughness_map', 'metalness_map',
             'emissive_map', 'light_map', 'environment_map'}

IMAGE = ('sensor_msgs/msg/Image', 'gz.msgs.Image')
INFO = ('sensor_msgs/msg/CameraInfo', 'gz.msgs.CameraInfo')
CLOUD = ('sensor_msgs/msg/PointCloud2', 'gz.msgs.PointCloudPacked')
SCAN = ('sensor_msgs/msg/LaserScan', 'gz.msgs.LaserScan')
PARAMS = ('ros_gz_interfaces/msg/ParamVec', 'gz.msgs.Param')
# Sensor type (gz:type for a custom sensor) -> the topics it has under its
# base topic: (suffix, (ROS type, gz type), direction). gz-sensors fixes the
# suffixes of the stock types; a lidar's are picked in lidar_topics.
TOPICS = {
    'camera': [('image', IMAGE), ('camera_info', INFO)],
    'rgbd_camera': [('image', IMAGE), ('depth_image', IMAGE), ('points', CLOUD),
                    ('camera_info', INFO)],
    'imu': [('', ('sensor_msgs/msg/Imu', 'gz.msgs.IMU'))],
    'magnetometer': [('', ('sensor_msgs/msg/MagneticField', 'gz.msgs.Magnetometer'))],
    'navsat': [('', ('sensor_msgs/msg/NavSatFix', 'gz.msgs.NavSat'))],
    'air_pressure': [('', ('sensor_msgs/msg/FluidPressure', 'gz.msgs.FluidPressure'))],
    'altimeter': [('', ('ros_gz_interfaces/msg/Altimeter', 'gz.msgs.Altimeter'))],
    'water_pressure': [('', ('sensor_msgs/msg/FluidPressure', 'gz.msgs.FluidPressure'))],
    'anemometer': [('', ('geometry_msgs/msg/TwistStamped', 'gz.msgs.Twist'))],
    'acoustic_receiver': [('', PARAMS), ('set', PARAMS, 'ROS_TO_GZ')],
}


class MountError(Exception):
    """An accessory cannot be mounted; the message says why."""


def find_model(spec, base_dir):
    """Return the SDF file of a model:// URI, a model directory or an SDF file."""
    if spec.startswith('model://'):
        name = spec[len('model://'):].strip('/')
        roots = [pathlib.Path(p) for p in
                 os.environ.get('GZ_SIM_RESOURCE_PATH', '').split(os.pathsep) if p]
        candidates = [root / name for root in roots]
    elif '://' in spec:
        raise MountError(f'{spec}: only model:// URIs and paths are mounted; '
                         'download a Fuel model first and give its directory')
    else:
        candidates = [(pathlib.Path(base_dir) / spec).resolve()]
    for path in candidates:
        if path.is_file():
            return path
        config = path / 'model.config'
        if config.is_file():
            sdf = ET.parse(config).getroot().findtext('sdf')
            return path / (sdf or 'model.sdf')
        if (path / 'model.sdf').is_file():
            return path / 'model.sdf'
    raise MountError(f'{spec}: no such model (looked in {[str(c) for c in candidates]})')


def pose_of(element):
    """Return (xyz, rpy in radians, relative_to) of an element's <pose>."""
    pose = element.find('pose')
    if pose is None:
        return '0 0 0', '0 0 0', None
    values = [float(v) for v in (pose.text or '').split()] or [0.0] * 6
    if len(values) != 6 or pose.get('rotation_format', 'euler_rpy') != 'euler_rpy':
        raise MountError(f'pose {pose.text!r}: only "x y z roll pitch yaw" poses are read')
    if pose.get('degrees', 'false') == 'true':
        values[3:] = [v * 3.141592653589793 / 180.0 for v in values[3:]]
    xyz, rpy = (' '.join(f'{v:g}' for v in part) for part in (values[:3], values[3:]))
    return xyz, rpy, pose.get('relative_to')


def triple(entry, key):
    """Return an entry's xyz or rpy as "a b c": three numbers, as text or a YAML list."""
    value = entry.get(key, '0 0 0')
    parts = value if isinstance(value, list) else str(value).split()
    try:
        numbers = [float(v) for v in parts if not isinstance(v, bool)]
    except (TypeError, ValueError):
        numbers = []
    if len(parts) != 3 or len(numbers) != 3 or not all(map(math.isfinite, numbers)):
        raise MountError(f'accessory {entry["name"]!r}: {key} {value!r} is not three numbers')
    return ' '.join(f'{v:g}' for v in numbers)


def sensor_type(sensor):
    """Return a sensor's type; a custom sensor's is its gz:type."""
    kind = sensor.get('type')
    return sensor.get(f'{{{GZ_NS}}}type', kind) if kind == 'custom' else kind


def lidar_topics(sensor):
    """Return a lidar's topics: the scan of a single ring, else the point cloud."""
    rings = sensor.findtext('lidar/scan/vertical/samples') or sensor.findtext(
        'ray/scan/vertical/samples') or '1'
    return [('', SCAN)] if int(rings) == 1 else [('points', CLOUD)]


def set_text(parent, tag, text):
    """Set the text of parent's child `tag`, creating it when missing."""
    child = parent.find(tag)
    if child is None:
        child = ET.SubElement(parent, tag)
    child.text = text


def name_sensor(sensor, base, frame):
    """Give a sensor its topic and frame; return its (topic, types, direction) list."""
    kind = sensor_type(sensor)
    # A type with no entry is named like the others and left unbridged.
    topics = lidar_topics(sensor) if kind in ('gpu_lidar', 'lidar') else TOPICS.get(kind, [])
    set_text(sensor, 'frame_id', frame)
    if kind == 'camera':
        # A camera's topic is its image; the others publish under theirs.
        set_text(sensor, 'topic', f'{base}/image')
        camera = sensor.find('camera')
        if camera is None:
            camera = ET.SubElement(sensor, 'camera')
        set_text(camera, 'camera_info_topic', f'{base}/camera_info')
    else:
        set_text(sensor, 'topic', base)
    return [(f'{base}/{t[0]}' if t[0] else base, t[1], t[2] if len(t) > 2 else 'GZ_TO_ROS')
            for t in topics]


def urdf_frame(name, parent, xyz, rpy):
    """Return the URDF elements of a massless frame fixed to its parent."""
    link = ET.Element('link', name=name)
    joint = ET.Element('joint', name=f'{name}_joint', type='fixed')
    ET.SubElement(joint, 'parent', link=parent)
    ET.SubElement(joint, 'child', link=name)
    ET.SubElement(joint, 'origin', xyz=xyz, rpy=rpy)
    return [link, joint]


def mount(entry, robot, base_dir):
    """
    Prepare one accessory for a robot.

    Return (sdf elements, urdf elements, bridge entries): the accessory's
    model, renamed and with its sensors named after the robot and the mount,
    and its fixed joint; the frames TF needs; the bridge entries.
    """
    if not isinstance(entry, dict):
        raise MountError(f'accessory {entry!r}: each accessory is a mapping of {sorted(KEYS)}')
    unknown = sorted(set(entry) - KEYS)
    if unknown or 'name' not in entry or 'model' not in entry:
        raise MountError(f'accessory {entry}: needs name and model, takes {sorted(KEYS)}')
    name, parent = entry['name'], entry.get('parent', 'base_link')
    if not isinstance(name, str) or not NAME.match(name) or name == VEHICLE:
        raise MountError(f'accessory name {name!r}: letters, digits and underscores, '
                         f'starting with a letter, and not {VEHICLE!r}')
    for key in ('model', 'parent'):
        if key in entry and not isinstance(entry[key], str):
            raise MountError(f'accessory {name!r}: {key} {entry[key]!r} is not a string')
    xyz, rpy = triple(entry, 'xyz'), triple(entry, 'rpy')
    sdf_file = find_model(entry['model'], base_dir)
    try:
        root = ET.parse(sdf_file).getroot()
    except ET.ParseError as e:
        raise MountError(f'{sdf_file}: {e}') from e
    model = root.find('model')
    if model is None or model.find('model') is not None or model.find('include') is not None:
        raise MountError(f'{sdf_file}: an accessory is one <model> of links, '
                         'with no nested model or include')
    if (model.findtext('static') or '').strip() in ('true', '1'):
        # Gazebo would not build the mount joint, and the vehicle would leave
        # the accessory behind.
        raise MountError(f'{sdf_file}: a static model cannot be mounted; '
                         'give its links inertials and drop <static>')
    model.set('name', name)
    for el in model.iter():
        if el.tag in PATH_TAGS and el.text and '://' not in el.text \
                and not os.path.isabs(el.text.strip()):
            el.text = str(sdf_file.parent / el.text.strip())
    old_pose = model.find('pose')
    if old_pose is not None:
        model.remove(old_pose)
    pose = ET.Element('pose', relative_to=parent)
    pose.text = f'{xyz} {rpy}'
    model.insert(0, pose)

    urdf = urdf_frame(name, parent, xyz, rpy)
    bridge = []
    links = {link.get('name') for link in model.findall('link')}
    for link in model.findall('link'):
        xyz, rpy, relative_to = pose_of(link)
        if relative_to not in links | {None, '__model__'}:
            raise MountError(f'{sdf_file}: link {link.get("name")!r} is posed relative to '
                             f'{relative_to!r}, which is not a link of the model')
        link_frame = f'{name}_{link.get("name")}'
        urdf += urdf_frame(link_frame, f'{name}_{relative_to}' if relative_to in links else name,
                           xyz, rpy)
        for sensor in link.findall('sensor'):
            xyz, rpy, relative_to = pose_of(sensor)
            if relative_to is not None:
                raise MountError(f'{sdf_file}: sensor {sensor.get("name")!r} is posed '
                                 'relative to another frame; pose it in its link')
            frame = f'{name}_{sensor.get("name")}'
            if frame != link_frame:
                urdf += urdf_frame(frame, link_frame, xyz, rpy)
            elif (xyz, rpy) != ('0 0 0', '0 0 0'):
                raise MountError(f'{sdf_file}: sensor {sensor.get("name")!r} is named as its '
                                 'link but posed away from it; rename one')
            for topic, (ros_type, gz_type), direction in name_sensor(
                    sensor, f'{robot}/{name}/{sensor.get("name")}', f'{robot}/{frame}'):
                item = {'ros_topic_name': f'/{topic}', 'gz_topic_name': f'/{topic}',
                        'ros_type_name': ros_type, 'gz_type_name': gz_type,
                        'direction': direction}
                if direction == 'GZ_TO_ROS':
                    item['lazy'] = True
                bridge.append(item)
    joint = ET.Element('joint', name=f'{name}_mount', type='fixed')
    ET.SubElement(joint, 'parent').text = parent
    ET.SubElement(joint, 'child').text = name
    return [model, joint], urdf, bridge


def keep_urdf_apart(vehicle, urdf_file):
    """
    Point a vehicle model that merges robot.urdf at a copy of it, vehicle.urdf.

    robot.urdf is about to gain the accessories' frames, for TF. A model
    that merges that same file would turn each of them into a link of the
    vehicle, next to the nested model of the same name.
    """
    text = vehicle.read_text()
    target = urdf_file.resolve()
    uris = {uri.text for uri in ET.fromstring(text).iter('uri') if uri.text and
            pathlib.Path(uri.text.strip().removeprefix('file://')).resolve() == target}
    if not uris:
        return
    kept = urdf_file.with_name('vehicle.urdf')
    shutil.copyfile(urdf_file, kept)
    for uri in uris:
        text = text.replace(f'>{uri}<', f'>file://{kept}<')
    vehicle.write_text(text)


def sdf_frames(model):
    """
    Return the frames a vehicle's SDF model names, or None when it cannot tell.

    An include brings frames that only Gazebo resolves.
    """
    if model.find('include') is not None:
        return None
    return {'__model__'} | {el.get('name') for tag in ('link', 'frame', 'joint', 'model')
                            for el in model.findall(tag)}


def mount_all(robot, directory, accessories_file):
    """Mount every accessory of the list on the instance in `directory`."""
    # The merged model names the vehicle's file by an absolute URI.
    directory = pathlib.Path(directory).resolve()
    accessories_file = pathlib.Path(accessories_file)
    entries = yaml.safe_load(accessories_file.read_text()) or []
    if not isinstance(entries, list):
        raise MountError(f'{accessories_file}: a list of accessories, '
                         f'not a {type(entries).__name__}')
    mounted = [mount(e, robot, accessories_file.parent) for e in entries]
    names = [e['name'] for e in entries]
    if len(set(names)) != len(names):
        raise MountError(f'{accessories_file}: mount names {names} must be unique')

    # Everything is checked before anything is written, so a list that is
    # refused leaves the instance as it was.
    vehicle = directory / 'vehicle.sdf'
    vehicle_model = ET.parse(directory / 'model.sdf').getroot().find('model')
    if any(uri.text == f'file://{vehicle}' for uri in vehicle_model.iter('uri')):
        raise MountError(f'{directory}: the instance carries accessories already; '
                         'produce it again before mounting')
    urdf_file = directory / 'robot.urdf'
    tree = ET.parse(urdf_file) if urdf_file.is_file() else None
    have = {link.get('name') for link in tree.getroot().findall('link')} \
        if tree is not None else sdf_frames(vehicle_model)
    for entry, (_, frames, _) in zip(entries, mounted):
        parent = entry.get('parent', 'base_link')
        if have is not None and parent not in have:
            raise MountError(f'accessory {entry["name"]!r}: the vehicle has no frame '
                             f'{parent!r} (frames: {sorted(have)})')
        if tree is not None:
            new = [f.get('name') for f in frames if f.tag == 'link']
            clash = sorted(have.intersection(new))
            if clash:
                raise MountError(f'accessory {entry["name"]!r}: frame(s) {clash} exist already')
            have.update(new)
            tree.getroot().extend(frames)

    (directory / 'model.sdf').replace(vehicle)
    if tree is not None:
        keep_urdf_apart(vehicle, urdf_file)
    sdf = ET.Element('sdf', version='1.12')
    model = ET.SubElement(sdf, 'model', name=robot)
    for tag in MODEL_ELEMENTS:
        if vehicle_model.find(tag) is not None:
            ET.SubElement(model, tag).text = vehicle_model.findtext(tag)
    include = ET.SubElement(model, 'include', merge='true')
    ET.SubElement(include, 'uri').text = f'file://{vehicle}'
    # A name of its own for the merged model: its frame is named after it,
    # and the vehicle's model already merged its URDF under the robot's.
    ET.SubElement(include, 'name').text = VEHICLE
    for elements, _, _ in mounted:
        model.extend(elements)
    ET.indent(sdf)
    (directory / 'model.sdf').write_text(ET.tostring(sdf, encoding='unicode'))
    if tree is not None:
        tree.write(urdf_file, encoding='unicode')

    bridge = [item for _, _, items in mounted for item in items]
    if bridge:
        bridge_file = directory / 'ros_gz_bridge.yaml'
        have = (yaml.safe_load(bridge_file.read_text()) or []) if bridge_file.is_file() else []
        bridge_file.write_text(yaml.safe_dump(have + bridge, sort_keys=False))
    return names


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--name', required=True, help='the instance name')
    ap.add_argument('--dir', required=True, help='the instance directory')
    ap.add_argument('--accessories', required=True, help='the accessory list (yaml)')
    args = ap.parse_args(argv)
    try:
        names = mount_all(args.name, args.dir, args.accessories)
    except MountError as e:
        sys.exit(f'mount_accessories: {e}')
    print(f'mounted {", ".join(names) or "nothing"} on {args.name}')


if __name__ == '__main__':
    main()
